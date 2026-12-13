"""车端仅跟踪和有限曲线选优：不导入ROS、搜索器、倒车状态机。"""
import math,time
import numpy as np
from geometry import wrap,integrate

def arc_lengths(path):return np.r_[0.,np.cumsum(np.linalg.norm(np.diff(path[:,:2],axis=0),axis=1))]

def from_xy(xy):
    xy=np.asarray(xy,float)
    keep=np.r_[True,np.linalg.norm(np.diff(xy,axis=0),axis=1)>1e-5];xy=xy[keep]
    s=arc_lengths(xy);dx=np.gradient(xy[:,0],s);dy=np.gradient(xy[:,1],s)
    yaw=np.unwrap(np.arctan2(dy,dx));k=np.gradient(yaw,s)
    return np.column_stack([xy,yaw,np.ones(len(xy)),k])

def nearest(path,pose,index=0,window=100):
    end=min(len(path),index+window)
    return index+int(np.argmin(np.linalg.norm(path[index:end,:2]-pose[:2],axis=1)))

class Tracker:
    def __init__(self,path,cfg,method='predictive_pp'):
        self.cfg=cfg;self.path=np.asarray(path);self.s=arc_lengths(path);self.index=0
        self.speed=0.;self.steer=0.;self.method=method;self.done=False;self.diagnostics={}
        if len(path)<2 or not np.isfinite(path).all() or np.any(path[:,3]<=0):raise ValueError('Only finite forward paths accepted')
    def replace(self,path,pose):
        self.path=np.asarray(path);self.s=arc_lengths(path);self.index=nearest(path,pose,self.index,100)
    def step(self,pose,speed,dt):
        cfg=self.cfg;p=np.array(pose,float);self.index=nearest(self.path,p,self.index,80)
        remaining=self.s[-1]-self.s[self.index]
        if remaining<.18 and math.dist(p[:2],self.path[-1,:2])<cfg.end_tolerance:
            self.done=True;return 0.,0.
        if self.method=='predictive_pp':
            scale=cfg.steering_right_scale if self.steer<0 else cfg.steering_left_scale
            p=np.array(integrate(p,max(0.,speed)*cfg.prediction_s,math.tan(self.steer/scale)/cfg.wheelbase))
        i=nearest(self.path,p,self.index,80)
        ld=cfg.lookahead+.20*max(0.,speed)
        j=min(len(self.path)-1,int(np.searchsorted(self.s,self.s[i]+ld)))
        dx,dy=self.path[j,:2]-p[:2];lateral=-math.sin(p[2])*dx+math.cos(p[2])*dy
        if self.method=='pid':
            ref=self.path[i];dx,dy=ref[:2]-p[:2]
            e=-math.sin(p[2])*dx+math.cos(p[2])*dy
            steering=math.atan(cfg.wheelbase*ref[4])+.8*wrap(ref[2]-p[2])+1.3*e
        else:
            steering=math.atan2(2*cfg.wheelbase*lateral,max(.04,dx*dx+dy*dy))
            if self.method=='predictive_pp':steering+=cfg.heading_gain*wrap(self.path[i,2]-p[2])
        road_steering=steering
        steering*=cfg.steering_right_scale if steering<0 else cfg.steering_left_scale
        steering=float(np.clip(steering,-cfg.steering_limit,cfg.steering_limit))
        self.steer=float(np.clip(steering,self.steer-cfg.steering_rate*dt,self.steer+cfg.steering_rate*dt))
        preview=self.path[i:min(len(self.path),j+15),4]
        target=cfg.turn_speed if np.max(abs(preview))>.35 else cfg.straight_speed
        target=min(target,math.sqrt(2*cfg.deceleration*max(0.,remaining-.03)))
        self.speed=float(np.clip(target,self.speed-cfg.deceleration*dt,self.speed+cfg.acceleration*dt))
        self.diagnostics=dict(index=self.index,cross_track=float(np.linalg.norm(self.path[i,:2]-p[:2])),remaining=float(remaining),road_steering=float(road_steering))
        return max(0.,self.speed),self.steer

def quintic(t):
    t=np.clip(t,0,1);return t**3*(10-15*t+6*t*t)

def passage_center(grid,cone,yaw,side):
    """沿规定绕行侧找真实墙面，平分桶表面到墙面的空隙；不是固定绕桶半径。"""
    normal=np.array([-math.sin(yaw),math.cos(yaw)])*side
    steps=np.arange(grid.cfg.cone_radius,math.hypot(*grid.shape)*grid.res,grid.res/4)
    xy=np.asarray(cone)+steps[:,None]*normal;ij=grid.ij(xy)
    valid=(ij[:,0]>=0)&(ij[:,0]<grid.shape[1])&(ij[:,1]>=0)&(ij[:,1]<grid.shape[0])
    free=np.zeros(len(steps),bool);free[valid]=grid.free[ij[valid,1],ij[valid,0]]
    hits=np.flatnonzero(~free)
    if not len(hits):return None
    wall_distance=max(0.,float(steps[hits[0]]-grid.res/8))
    radius=grid.cfg.cone_radius;distance=(radius+wall_distance)/2
    if wall_distance-radius<=2*grid.cfg.half_width:return None
    target=np.r_[np.asarray(cone)+normal*distance,yaw]
    return dict(pose=target,normal=normal,distance=distance,wall_distance=wall_distance,
                nominal_gap=(wall_distance-radius)/2-grid.cfg.half_width)


def _connector(grid,start,goal,max_length):
    """固定六类解析圆弧，只有前进；不建立在线搜索树。"""
    from dubins_geometry import words
    for length,curves,lengths in words(start,goal,grid.cfg.minimum_radius):
        if length>max_length:continue
        pose=start;parts=[[*start,1.,curves[0]]]
        for k,d in zip(curves,lengths):
            if d<1e-9:continue
            for u in np.linspace(0,d,max(1,math.ceil(d/grid.cfg.path_spacing))+1)[1:]:
                parts.append([*integrate(pose,u,k),1.,k])
            pose=parts[-1][:3]
        path=np.asarray(parts)
        if len(path)>1 and grid.clear(path):return path
    return None


def passage_index(route,index,cone,pass_yaw=None):
    ids=np.arange(index,len(route))
    if pass_yaw is not None:ids=ids[np.cos(route[ids,2]-pass_yaw)>.85]
    if not len(ids):return None
    return int(ids[np.argmin(np.linalg.norm(route[ids,:2]-cone,axis=1))])


def choose_bypass(grid,route,index,cone,side=0,pass_yaw=None):
    """围绕桶墙中点选有限前进曲线，优先平衡净距，再比较长度。"""
    begun=time.perf_counter();cfg=grid.cfg;s=arc_lengths(route)
    ci=passage_index(route,index,cone,pass_yaw);best=None;tested=0
    if ci is None:return None,dict(reason="task_section_not_ahead",ms=(time.perf_counter()-begun)*1000)
    if s[ci]-s[index]<.45:return None,dict(reason='late_detection',ms=(time.perf_counter()-begun)*1000)
    ref=route[ci];normal=np.array([-math.sin(ref[2]),math.cos(ref[2])])
    def offer(path,direction,center,lo,hi):
        nonlocal best,tested
        tested+=1;section=path[lo:hi]
        if len(section)<2 or np.max(abs(section[:,4]))>1/cfg.minimum_radius+.001:return
        if not grid.clear(section):return
        j=int(np.argmin(np.linalg.norm(section[:,:2]-cone,axis=1)))
        delta=float(np.dot(section[j,:2]-cone,center['normal']))
        if delta<=cfg.cone_radius+cfg.half_width:return
        # 距中点越近，两侧净距越均衡。只作代价，不大幅膨胀障碍物。
        imbalance=abs(delta-center['distance'])
        score=35*imbalance+float(arc_lengths(section)[-1])+.03*np.sum(abs(np.diff(section[:,4])))
        if best is None or score<best[0]:best=(score,path,direction,center,imbalance)
    for direction in ([side] if side else [-1,1]):
        center=passage_center(grid,cone,ref[2] if pass_yaw is None else pass_yaw,direction)
        if center is None:continue
        for fraction in [1.,.9,1.1]:
            target=np.r_[np.asarray(cone)+center['normal']*(center['distance']*fraction),center['pose'][2]]
            offset=float(np.dot(target[:2]-ref[:2],normal))
            for span in [2.6,3.4,1.8]:
                left=max(s[index]+.08,s[ci]-span);right=min(s[-1],s[ci]+span)
                if s[ci]-left<.4 or right-s[ci]<.4:continue
                bump=np.where(s<=s[ci],quintic((s-left)/(s[ci]-left)),1-quintic((s-s[ci])/(right-s[ci])))
                normals=np.column_stack((-np.sin(route[:,2]),np.cos(route[:,2])))
                path=from_xy(route[:,:2]+bump[:,None]*offset*normals)
                if len(path)==len(route):offer(path,direction,center,max(0,index-1),min(len(path),int(np.searchsorted(s,right))+3))
                if best is not None and best[4]<.02:
                    return best[1],dict(ms=(time.perf_counter()-begun)*1000,candidates=tested,reason='selected',side=best[2],target=best[3]['pose'].tolist(),nominal_gap=best[3]['nominal_gap'],midpoint_error=best[4],selection='first_valid_centered')
            # 曲率已接近上限时，横向平移可能无法衔接，改用两段解析圆弧。
            entry=min(ci-1,int(np.searchsorted(s,s[index]+.12)))
            if entry<=index:continue
            first=_connector(grid,route[entry,:3],target,1.5*(s[ci]-s[entry])+.5)
            if first is None:continue
            for after in [1.5,2.5,3.5]:
                exit_i=min(len(route)-1,int(np.searchsorted(s,s[ci]+after)))
                second=_connector(grid,target,route[exit_i,:3],1.5*(s[exit_i]-s[ci])+.5)
                if second is None:continue
                path=np.vstack([route[:entry],first,second[1:],route[exit_i+1:]])
                offer(path,direction,center,entry,entry+len(first)+len(second)-1)
                if best is not None and best[4]<.02:
                    return best[1],dict(ms=(time.perf_counter()-begun)*1000,candidates=tested,reason='selected',side=best[2],target=best[3]['pose'].tolist(),nominal_gap=best[3]['nominal_gap'],midpoint_error=best[4],selection='first_valid_centered')
    info=dict(ms=(time.perf_counter()-begun)*1000,candidates=tested,reason='selected' if best else 'no_forward_curve')
    if best:info.update(side=best[2],target=best[3]['pose'].tolist(),nominal_gap=best[3]['nominal_gap'],midpoint_error=best[4])
    return (best[1] if best else None),info

class ForwardPWM:
    """连续正向速度PI；没有倒车、换挡、定期脉冲。"""
    def __init__(self,cfg):self.cfg=cfg;self.integral=0.;self.started=None;self.was_moving=False
    def step(self,target,speed,now,dt):
        p=self.cfg
        if target<=0:self.integral=0.;return p.motor_neutral
        if self.started is None:self.started=now
        if speed>.06:self.was_moving=True
        error=target-speed
        self.integral=float(np.clip(self.integral+error*dt,-1,1))
        raw=p.forward_pwm+p.speed_kp*error+p.speed_ki*self.integral
        if speed>target+.04:self.integral=min(0.,self.integral);raw=min(raw,p.forward_min-1)
        if not self.was_moving and now-self.started<p.startup_boost_s:raw=max(raw,p.startup_pwm)
        return int(np.clip(raw,p.motor_neutral,p.forward_max))
