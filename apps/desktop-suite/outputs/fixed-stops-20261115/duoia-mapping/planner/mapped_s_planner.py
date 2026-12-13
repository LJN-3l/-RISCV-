"""离线候选：实测地图 + 已观测两桶，联合规划强制交替侧S弯。无SSH/电机。

桶坐标必须来自观测或显式合成测试；比例先验不能冒充检测。
有限门点图用解析前进圆弧连接，按墙/桶间空间选门点，不拟合世界坐标。
"""
import sys,math,time
from pathlib import Path
import numpy as np
BASE=Path(__file__).resolve().parent
sys.path.insert(0,str(BASE))
from geometry import Map
from core import _connector,passage_center,arc_lengths
from wall_geometry import boundary_cost
from cooperative_planner import CooperativePlanner,Options

def cone_body_gap(path,cone,cfg):
    """整段矩形车身到桶表面的最近距离，用于两桶额外净距检查。"""
    path=np.asarray(path);d=np.asarray(cone)-path[:,:2]
    c=np.cos(path[:,2]);s=np.sin(path[:,2]);x=d[:,0]*c+d[:,1]*s;y=-d[:,0]*s+d[:,1]*c
    qx=np.maximum.reduce([-cfg.rear_extent-x,np.zeros(len(x)),x-cfg.front_extent])
    return float(np.min(np.hypot(qx,np.maximum(abs(y)-cfg.half_width,0))-cfg.cone_radius))

def mapped_passage_center(grid,target):
    """Measure from the mapped cone surface to the wall, keeping original collision data.

    Occupancy threshold halos can extend beyond the nominal 14cm radius.
    Ignore only this isolated component for this wall-distance ray, never for
    footprint validation. Unknown space or an attached wall is not removed.
    """
    if target.get('observation')!='occupied_map_component':
        return passage_center(grid,target['xy'],target['yaw'],target['side'])
    from scipy.ndimage import label
    dark,_=label(grid.pixels<90,np.ones((3,3)))
    blocked,_=label(~grid.free,np.ones((3,3)))
    ident=target.get('component')
    if not isinstance(ident,int) or ident<=0:raise ValueError('Missing mapped cone component identity')
    ids=np.unique(blocked[dark==ident]);ids=ids[ids>0]
    if len(ids)!=1:raise ValueError('Mapped cone does not have one isolated occupancy component')
    own=blocked==ids[0];yy,xx=np.where(own)
    if not len(xx) or max(np.ptp(xx)+1,np.ptp(yy)+1)*grid.res>.60:
        raise ValueError('Mapped cone occupancy joins wall/unknown space; cannot separate wall distance')
    cone=np.asarray(target['xy']);yaw=target['yaw'];normal=np.array([-math.sin(yaw),math.cos(yaw)])*target['side']
    steps=np.arange(0.,math.hypot(*grid.shape)*grid.res,grid.res/4)
    ij=grid.ij(cone+steps[:,None]*normal)
    inside=(ij[:,0]>=0)&(ij[:,1]>=0)&(ij[:,0]<grid.shape[1])&(ij[:,1]<grid.shape[0])
    self_hit=np.zeros(len(steps),bool);free=np.zeros(len(steps),bool)
    self_hit[inside]=own[ij[inside,1],ij[inside,0]]
    free[inside]=grid.free[ij[inside,1],ij[inside,0]]
    hits=np.flatnonzero(~(free|self_hit))
    if not len(hits):return None
    wall_index=hits[0];wall=max(0.,float(steps[wall_index]-grid.res/8))
    near_self=np.flatnonzero(self_hit[:wall_index])
    surface=max(grid.cfg.cone_radius,float(steps[near_self[-1]]+grid.res/8) if len(near_self) else grid.cfg.cone_radius)
    if wall-surface<=2*grid.cfg.half_width:return None
    distance=(surface+wall)/2
    return dict(pose=np.r_[cone+normal*distance,yaw],normal=normal,distance=distance,
                wall_distance=wall,cone_surface_distance=surface,
                nominal_gap=(wall-surface)/2-grid.cfg.half_width)

def crossing_proof(path,targets,cfg):
    """实际轨迹也可调用：正确侧、正确方向、顺序过平面，车尾随后越过桶。"""
    path=np.asarray(path);last=-1.;proof=[]
    for t in targets:
        axis=np.array([math.cos(t['yaw']),math.sin(t['yaw'])]);normal=np.array([-axis[1],axis[0]])*t['side']
        d=path[:,:2]-t['xy'];a=d@axis;b=d@normal
        candidates=np.flatnonzero((a[:-1]<-1e-8)&(a[1:]>=-1e-8))
        found=None
        for i in candidates:
            u=float(np.clip(-a[i]/(a[i+1]-a[i]),0,1));lat=float(b[i]+u*(b[i+1]-b[i]))
            if i+u<=last or math.cos(path[i,2]-t['yaw'])<.5:continue
            # 此处只验证绕行方向；斜着通过时的真实矩形/圆桶碰撞由整段扫掠独立验证。
            if lat<cfg.cone_radius+cfg.half_width or lat>t.get('max_lateral',math.inf):continue
            if not np.any(a[i+1:]>cfg.rear_extent+cfg.cone_radius):continue
            found=dict(id=t['id'],index=float(i+u),lateral_m=lat);last=i+u;break
        if found is None:return False,proof
        proof.append(found)
    return len(proof)==2,proof

def plan(folder,cfg,start,end,targets,reference_only=False,start_corridor_m=0.):
    begun=time.perf_counter()
    if len(targets)!=2 or targets[0]['side']*targets[1]['side']!=-1:raise ValueError('需要两桶、顺序明确、交替侧绕行')
    allowed=('observed','synthetic_test','reference_prior') if reference_only else ('observed','synthetic_test')
    if any(t.get('source') not in allowed for t in targets):raise ValueError('禁止将比例先验冒充已观测桶位')
    targets=[dict(t) for t in targets];cones=[t['xy'] for t in targets];g=Map(folder,cfg,cones);walls=Map(folder,cfg)
    if not g.pose_clear(start) or not g.pose_clear(end):raise ValueError('起终点车身冲突')
    extras=[cfg.first_cone_extra_clearance,cfg.second_cone_extra_clearance]
    def extra_clear(part):
        return all(extra<=0 or cone_body_gap(part,cone,cfg)>=max(.10,cfg.cone_clearance)+extra-1e-6 for cone,extra in zip(cones,extras))
    layers=[]
    for task_index,t in enumerate(targets):
        center=mapped_passage_center(walls,t)
        if center is None:raise ValueError('规定绕行侧没有车身空间')
        minimum=cfg.cone_radius+cfg.half_width+max(.10,cfg.cone_clearance)
        minimum+=extras[task_index]
        maximum=center['wall_distance']-cfg.half_width-.08
        if maximum<minimum:raise ValueError('规定侧通道过窄')
        t['max_lateral']=maximum
        t['wall_distance_m']=center['wall_distance']
        t['mapped_cone_surface_m']=center.get('cone_surface_distance',cfg.cone_radius)
        # 优先居中；必要时只在真实可用空隙内改变偏移。不缩车、不放宽碰撞检查。
        outward=cfg.first_cone_path_offset if task_index==0 else cfg.second_cone_extra_clearance
        preferred=center['distance']+outward
        preferred=min(preferred,maximum)
        distances=np.unique(np.r_[np.clip([preferred,.75*center['distance']+outward,minimum],minimum,maximum),
                                   np.linspace(minimum,maximum,max(2,math.ceil((maximum-minimum)/.04)+1))])
        layer=[]
        for distance in distances:
            for angle in (0.,-.4,-.2,.2,.4):
                pose=np.r_[np.asarray(t['xy'])+center['normal']*distance,t['yaw']+angle]
                if g.pose_clear(pose):layer.append((pose,3*abs(distance-preferred)))
        if not layer:raise ValueError('绕行门点无有效车身姿态')
        layers.append(layer)
    end_pose=np.asarray(end,float)
    # 位置必须严格等于记录终点；只允许收尾航向就近微调，否则窄场地最后一段常接不上。
    end_variants=[(end_pose,0.)]+[(np.r_[end_pose[:2],end_pose[2]+dyaw],.3*abs(dyaw)) for dyaw in (-.1,.1,-.2,.2,-.3,.3)]
    layers.append([(q,pen) for q,pen in end_variants if g.pose_clear(q)]);states=[(0.,np.asarray(start),[])];tested=0
    entry_info=None
    if start_corridor_m>0:
        from wall_geometry import wall_distances
        origin=np.asarray(start,float);axis=np.array([math.cos(origin[2]),math.sin(origin[2])]);normal=np.array([-axis[1],axis[0]])
        distances=np.linspace(0.,start_corridor_m,21);centers=[]
        for distance in distances:
            left,right=wall_distances(walls,np.r_[origin[:2]+distance*axis,origin[2]])
            if min(left,right)<=0:raise ValueError('起步通道方向被墙阻断')
            centers.append((left-right)/2)
        slope,offset=np.polyfit(distances,centers,1)
        if max(abs(np.asarray(centers)-(slope*distances+offset)))>.10:raise ValueError('起步段不是稳定直通道，拒绝强制拉直')
        heading=origin[2]+math.atan(slope);direction=np.array([math.cos(heading),math.sin(heading)])
        length=max(start_corridor_m,float((np.asarray(cones[0])-origin[:2])@direction)-cfg.minimum_radius-cfg.front_extent)
        along=np.linspace(0.,length,math.ceil(length/cfg.path_spacing)+1)
        entry=np.column_stack((origin[:2]+along[:,None]*direction,np.full(len(along),heading),np.ones(len(along)),np.zeros(len(along))))
        if not g.clear(entry) or not extra_clear(entry):raise ValueError('沿通道起步直线与墙或桶冲突，请调整起点后重新建图')
        goal=entry[-1,:3];states=[(length,goal,[entry])]
        entry_info=dict(distance_m=length,fit_distance_m=start_corridor_m,heading_rad=heading,start_pose=entry[0,:3].tolist(),end_pose=goal.tolist(),policy='straight_parallel_to_corridor',align_vehicle_before_start=True)
    for stage,layer in enumerate(layers):
        next_states=[]
        for goal,penalty in layer:
            best=None
            for cost,pose,parts in states:
                tested+=1;distance=math.dist(pose[:2],goal[:2])
                part=_connector(g,pose,goal,min(20.,distance*2.5+4.))
                if part is None:continue
                if not extra_clear(part):continue
                if stage==1:
                    axis=np.array([math.cos(targets[0]['yaw']),math.sin(targets[0]['yaw'])])
                    if np.min(np.diff(part[:,:2],axis=0)@axis)<-.001:continue
                length=arc_lengths(part)[-1]
                score=cost+length+penalty+length*6*boundary_cost(walls,part,.22)
                if best is None or score<best[0]:best=(float(score),goal,parts+[part])
            if best:next_states.append(best)
        # 解析圆弧不能穿越入口隔板时，电脑搜索入口连接；车端不承担这棵树。
        if not next_states and stage in (0,2):
            ranked=sorted([(cost+penalty,pose,parts,goal,penalty) for cost,pose,parts in states for goal,penalty in layer],key=lambda x:x[0])
            with CooperativePlanner(g,Options(workers=4,weight=12,seconds=45,improve_seconds=.3,wall_weight=12,wall_comfort=.22)) as engine:
                for _,pose,parts,goal,penalty in ranked[:3]:
                    try:
                        print('PC SEARCH connection stage',stage+1,'goal',goal,flush=True)
                        part,info=engine.search(pose,goal,reverse=False)
                    except RuntimeError:continue
                    if not extra_clear(part):continue
                    cost=sum(float(arc_lengths(p)[-1]) for p in parts)
                    next_states.append((cost+float(arc_lengths(part)[-1])+penalty,goal,parts+[part]))
                    break
        states=next_states
        if not states:raise RuntimeError(f'有限圆弧图第{stage+1}层无连接；不代表几何无解')
    for cost,_,parts in sorted(states,key=lambda p:p[0]):
        path=np.vstack([p if i==0 else p[1:] for i,p in enumerate(parts)])
        ok,proof=crossing_proof(path,targets,cfg)
        if __import__('os').environ.get('DUOIA_PLAN_DEBUG'):
            import os
            print('[DEBUG-plan-1] cost=%.3f ok=%s proof=%s clear=%s extra=%s endyaw=%.3f'%(cost,ok,[p['id'] for p in proof],g.clear(path),extra_clear(path),path[-1,2]),flush=True)
        if ok and g.clear(path) and extra_clear(path):
            return path,dict(start_corridor=entry_info,seconds=time.perf_counter()-begun,edges=tested,cost=cost,proof=proof,targets=targets,length_m=float(arc_lengths(path)[-1]),cone_body_gaps_m=[cone_body_gap(path,c,cfg) for c in cones],first_cone_extra_clearance_m=cfg.first_cone_extra_clearance,first_cone_path_offset_m=cfg.first_cone_path_offset,second_cone_extra_clearance_m=cfg.second_cone_extra_clearance,forward_only=True,rectangle_clear=True,reference_only=reference_only,actual_cones_confirmed=all(t['source']=='observed' for t in targets))
    raise RuntimeError('完整路线未通过两桶顺序/侧向/车身检查')
