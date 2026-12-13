"""单搜索树、并行边计算的离线候选规划器（不是修改后的 Smac）。

协调进程独占 OPEN、最优代价与父节点；工作进程只检查独立圆弧。
同一个状态不会交给八份独立搜索，批次结果按输入顺序合并。
保持树一致性，不宣称严格最优；加权启发和有限批次属于近似搜索。
"""
import heapq,math,os,time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
import multiprocessing as mp
import numpy as np
from geometry import Map,integrate,wrap
from dubins_geometry import words
from wall_geometry import boundary_cost


@dataclass(frozen=True)
class Options:
    workers: int=4                 # 车端默认四个边计算进程，另外留控制/传感器余量
    batch: int=12                  # 同一棵树每批弹出节点数，与核数无关，便于一致性比较
    seconds: float=45.            # 单段搜索预算；不是车辆运行时限
    nodes: int=100000
    weight: float=1.7             # 搜索加速权重；不承诺最短路径
    wall_weight: float=8.         # 墙面软代价，覆盖实测横向偏差；不增加禁行膨胀
    wall_comfort: float=.30       # 优选车身净距；不是障碍膨胀或禁行阈值
    reverse_extra: float=1.8      # 倒车额外时间成本倍数
    shift_seconds: float=3.       # 起停、换挡、重新克服静摩擦的估计总耗时
    improve_seconds: float=2.     # 有解后比较更好解的时间；不影响行驶控制
    connector_every: int=12


_GRID=None
_OPT=None
_CANCEL=None


def _init(folder,cfg,cones,opt,cancel=None):
    global _GRID,_OPT,_CANCEL
    _GRID=Map(folder,cfg,cones);_OPT=opt;_CANCEL=cancel


def _cost(route,old_sign):
    cfg=_GRID.cfg;o=_OPT
    ds=np.linalg.norm(np.diff(route[:,:2],axis=0),axis=1)
    signs=route[1:,3]
    speeds=np.where(signs<0,cfg.reverse_speed,np.where(abs(route[1:,4])>.05,cfg.turn_speed,cfg.straight_speed))
    seconds=float(np.sum(ds/speeds*np.where(signs<0,o.reverse_extra,1.)))
    changes=np.count_nonzero(np.diff(np.r_[old_sign,signs]))
    # 距离偏好随计划速度/延迟增长；只加软代价，不扩大墙格或车身。
    # 延迟、减速度是候选参数，并不声称已经完成硬件标定。
    speed=float(np.max(speeds))
    delay=max(cfg.forward_delay_seconds,cfg.steering_prediction_seconds)
    comfort=o.wall_comfort+speed*delay+speed*speed/(2*cfg.deceleration)
    wall=boundary_cost(_GRID,route,comfort)
    return seconds+o.shift_seconds*int(changes)+float(ds.sum())*o.wall_weight*wall


def _arc(pose,sign,k,length):
    distances=np.linspace(0,length,max(1,math.ceil(length/_GRID.cfg.path_spacing))+1)
    return np.asarray([(*integrate(pose,sign*d,k),sign,k) for d in distances])


def _evaluate(job):
    """工作进程不知道 OPEN/父节点表，不能独立规划或修改搜索树。"""
    ident,pose,old_sign,goals,analytic,reverse,cones,goal_gear,first_gear=job;g=_GRID;p=g.cfg
    g.cones=cones
    edges=[];tails=[]
    signs=[s for s in ((1,-1) if reverse else (1,)) if first_gear is None or s==first_gear]
    specs=[(s,k) for s in signs for k in (0.,-1/p.minimum_radius,1/p.minimum_radius,-.5/p.minimum_radius,.5/p.minimum_radius)]
    arcs=np.array([_arc(pose,s,k,p.primitive_length) for s,k in specs])
    if _CANCEL is not None and _CANCEL.is_set():raise InterruptedError('Planning cancelled')
    for (sign,k),route,clear in zip(specs,arcs,g.clear_many(arcs)):
        if clear:edges.append((tuple(route[-1,:3]),sign,k,_cost(route,old_sign)))
    for goal,sign in ((goal,sign) for goal in goals for sign in signs):
        if not analytic or (goal_gear is not None and sign!=goal_gear):continue
        a=np.asarray(pose).copy();b=np.asarray(goal).copy()
        if sign<0:a[2]+=math.pi;b[2]+=math.pi
        for length,curves,lengths in words(a,b,p.minimum_radius):
            if length>p.connector_max_length:continue
            now=pose;parts=[]
            for curve,d in zip(curves,lengths):
                part=_arc(now,sign,sign*curve,d);now=part[-1,:3]
                parts.append(part if not parts else part[1:])
            route=np.vstack(parts)
            if math.dist(route[-1,:2],goal[:2])>1e-6 or abs(wrap(route[-1,2]-goal[2]))>1e-6:continue
            if g.clear(route):tails.append((_cost(route,old_sign),route))
    return ident,edges,min(tails,key=lambda t:t[0]) if tails else None,os.getpid()


def potential(grid,goal):
    """单份二维启发场。只提供方向，真实车身约束在并行圆弧检查。"""
    # 用车体内切圆排除肯定过不去的缝隙，否则点机器人启发会反复引向死缝。
    # 最终仍用完整矩形碰撞检查；这里没有人为增大车身或外接圆膨胀。
    inner=min(grid.cfg.half_width,grid.cfg.front_extent,grid.cfg.rear_extent)
    allowed=grid.free & (grid.distance>inner)
    result=np.full(grid.shape,np.inf);x,y=grid.ij(goal[:2]);result[y,x]=0.;queue=[(0.,x,y)]
    moves=[(dx,dy,math.hypot(dx,dy)*grid.res) for dx in (-1,0,1) for dy in (-1,0,1) if dx or dy]
    while queue:
        d,x,y=heapq.heappop(queue)
        if d>result[y,x]:continue
        for dx,dy,c in moves:
            xx,yy=x+dx,y+dy
            if 0<=xx<grid.shape[1] and 0<=yy<grid.shape[0] and allowed[yy,xx] and d+c<result[yy,xx]:
                result[yy,xx]=d+c;heapq.heappush(queue,(d+c,xx,yy))
    return result


class CooperativePlanner:
    """同一地图复用工作池；换地图需重建实例，不复用旧地图启发场。"""
    def __init__(self,grid,options=Options(),cancel=None):
        self.grid=grid;self.options=options;self.pool=None;self.cancel=cancel
        cores=len(os.sched_getaffinity(0)) if hasattr(os,'sched_getaffinity') else os.cpu_count() or 1
        self.workers=max(1,min(options.workers,cores))
        if self.workers>1:
            self.pool=ProcessPoolExecutor(self.workers,mp_context=mp.get_context('spawn'),initializer=_init,
                                          initargs=(str(grid.directory),grid.cfg,grid.cones,options,cancel))
        else:_init(str(grid.directory),grid.cfg,grid.cones,options,cancel)

    def close(self):
        if self.pool:self.pool.shutdown(wait=True,cancel_futures=True);self.pool=None

    def __enter__(self):return self
    def __exit__(self,*_):self.close()

    def search(self,start,goal,reverse=True,goal_gear=None,start_gear=None,seconds=None,goal_yaws=None):
        g=self.grid;p=g.cfg;o=self.options;start=tuple(map(float,start[:3]));goal=tuple(map(float,goal[:3]));begun=time.monotonic()
        if not np.isfinite([*start,*goal]).all():raise ValueError('Nonfinite planning pose')
        budget=o.seconds if seconds is None else seconds
        if budget<=0:raise ValueError('Planning budget must be positive')
        if start_gear not in (None,-1,1) or goal_gear not in (None,-1,1):raise ValueError('Invalid gear')
        if not g.pose_clear(start):raise ValueError('起点车身与地图冲突')
        goals=[goal] if goal_yaws is None else [(goal[0],goal[1],float(wrap(yaw))) for yaw in goal_yaws]
        if not goals or not np.isfinite(goals).all():raise ValueError('Invalid endpoint headings')
        goals=[target for target in goals if g.pose_clear(target)]
        if not goals:raise ValueError('目标车身与地图冲突')
        hfield=potential(g,goal);bins=round(2*math.pi/p.search_yaw)
        if math.dist(start[:2],goal[:2])<1e-7 and abs(wrap(start[2]-goal[2]))<1e-7:
            sign=goal_gear or start_gear or 1
            return np.array([[*start,sign,0.],[*goal,sign,0.]]),dict(seconds=0.,expanded=0,search_trees=1,workers=self.workers)
        def key(v,sign):
            uv=(np.asarray(v[:2])-g.origin)@g.rotation
            return (round(uv[0]/p.search_xy),round(uv[1]/p.search_xy),round(((v[2]-g.angle)%(2*math.pi))*bins/(2*math.pi))%bins,sign)
        def heuristic(v):
            x,y=g.ij(v[:2]);d=hfield[y,x] if 0<=x<g.shape[1] and 0<=y<g.shape[0] else math.inf
            if not math.isfinite(d):d=math.dist(v[:2],goal[:2])
            return max(d,p.minimum_radius*min(abs(wrap(v[2]-target[2])) for target in goals))/p.straight_speed
        initial_gear=start_gear or 1
        states=[(start,-1,0.,initial_gear,0.)];best={key(start,initial_gear):0.};queue=[(o.weight*heuristic(start),0)];expanded=0
        incumbent=None;found=None;jobs_by_pid={};stop='frontier_exhausted';last_report=begun
        while queue:
            now=time.monotonic()
            if now-last_report>=10:
                print('SEARCH elapsed=%.1fs expanded=%d states=%d incumbent=%s'%(now-begun,expanded,len(states),incumbent is not None),flush=True);last_report=now
            if self.cancel is not None and self.cancel.is_set():raise InterruptedError('Planning cancelled')
            if now-begun>budget or len(states)>=o.nodes:stop='search_budget';break
            if found is not None and now-found>o.improve_seconds:stop='incumbent_comparison_budget';break
            jobs=[]
            while queue and len(jobs)<o.batch:
                _,i=heapq.heappop(queue);pose,parent,k,sign,cost=states[i]
                if cost>best.get(key(pose,sign),math.inf)+1e-9:continue
                if incumbent is not None and cost+heuristic(pose)>=incumbent[0]:continue
                expanded+=1
                analytic=expanded==1 or expanded%o.connector_every==0
                jobs.append((i,pose,sign,goals,analytic,reverse,g.cones,goal_gear,start_gear if i==0 else None))
            if not jobs:continue
            results=self.pool.map(_evaluate,jobs,chunksize=1) if self.pool else map(_evaluate,jobs)
            # 父节点始终是不可变记录；只有协调进程更新最优代价和队列。
            for i,edges,tail,pid in results:
                jobs_by_pid[pid]=jobs_by_pid.get(pid,0)+1
                pose,parent,k,sign,cost=states[i]
                if tail is not None and (incumbent is None or cost+tail[0]<incumbent[0]):
                    incumbent=(cost+tail[0],i,tail[1]);found=found or time.monotonic()
                for end,newsign,curve,edge in edges:
                    new=cost+edge;cell=key(end,newsign)
                    if new>=best.get(cell,math.inf):continue
                    best[cell]=new;states.append((end,i,curve,newsign,new));index=len(states)-1
                    heapq.heappush(queue,(new+o.weight*heuristic(end),index))
        if incumbent is None:raise RuntimeError(f'单树搜索尚未找到路径：{stop}, expanded={expanded}；不是几何无解证明')
        cost,i,tail=incumbent;parts=[]
        distances=np.linspace(0,p.primitive_length,math.ceil(p.primitive_length/p.path_spacing)+1)[1:]
        while states[i][1]>=0:
            pose,parent,k,sign,_=states[i]
            parts.append(np.asarray([(*integrate(states[parent][0],sign*d,k),sign,k) for d in distances]));i=parent
        path=np.vstack([np.array([[*start,1,0.]]),*reversed(parts),tail[1:]])
        path[0,3:]=path[1,3:]
        if not g.clear(path):raise RuntimeError('合并后整车扫掠检查不通过')
        return path,dict(seconds=time.monotonic()-begun,expanded=expanded,states=len(states),estimated_cost=cost,
                         search_trees=1,workers=self.workers,jobs_by_pid=jobs_by_pid,stop=stop,optimality='not guaranteed')
