import json,math
import numpy as np
from scipy.ndimage import label,find_objects
from geometry import Map,wrap
from config import CFG
POSE_SNAP_RADIUS=.30  # 起终点记录的姿态允许就近微调的最大距离
POSE_SNAP_YAW=.20     # 允许的航向微调（弧度）
def snap_pose(g,pose,radius=POSE_SNAP_RADIUS):
    """记录点若处在墙/桶边缘，就近找一个整车无碰撞的等价姿态；不缩小车身、不忽略碰撞。
    找不到容差内的姿态时返回 None，并给出至少需要离开的距离，供上游报错。"""
    pose=np.asarray(pose,float)
    if g.pose_clear(pose):return pose,None
    def search(limit):
        best=None
        for dyaw in (0.,-.05,.05,-.1,.1,-.15,.15,-.2,.2):
            steps=max(1,int(round(limit/.02)))
            for k in range(steps+1):
                dist=k*.02
                count=1 if k==0 else max(8,int(round(2*math.pi*dist/.02)))
                for ang in np.linspace(0,2*math.pi,count,endpoint=False):
                    cand=np.array([pose[0]+dist*math.cos(ang),pose[1]+dist*math.sin(ang),pose[2]+dyaw])
                    if g.pose_clear(cand):
                        cost=dist+.3*abs(dyaw)
                        if best is None or cost<best[0]:best=(cost,cand)
        return best
    best=search(radius)
    if best is None:
        far=search(.60)
        return None,(dict(needed_m=float(round(far[0],2))) if far else dict(needed_m=None))
    return best[1],dict(dx=float(round(best[1][0]-pose[0],4)),dy=float(round(best[1][1]-pose[1],4)),
                        dyaw=float(round(float(wrap(best[1][2]-pose[2])),4)),distance=float(round(best[0],4)))
def scan(folder):
    g=Map(folder,CFG)
    start=json.loads((folder/'start_pose.json').read_text())
    end=json.loads((folder/'end_pose.json').read_text())
    poses=[np.array([start['x'],start['y'],start['yaw_rad']],float),np.array([end['x'],end['y'],end['yaw_rad']],float)]
    adjustments=[]
    for i,p in enumerate(poses):
        snapped,info=snap_pose(g,p)
        if snapped is None:raise ValueError(('记录起点' if i==0 else '记录终点')+'车身与原始地图冲突，容差内无法微调；至少需离开障碍 '+str(info.get('needed_m'))+' m')
        adjustments.append(info);poses[i]=snapped
    start=dict(start,x=float(poses[0][0]),y=float(poses[0][1]),yaw_rad=float(poses[0][2]))
    end=dict(end,x=float(poses[1][0]),y=float(poses[1][1]),yaw_rad=float(poses[1][2]))
    yaw=start['yaw_rad'];forward=np.array([math.cos(yaw),math.sin(yaw)])
    left=np.array([-forward[1],forward[0]])
    origin=np.array([start['x'],start['y']])
    turn=1 if (np.array([end['x'],end['y']])-origin)@left>0 else -1
    labels,n=label(g.pixels<90,np.ones((3,3)));candidates=[]
    # 深色像素可能被灰色占用格分隔；仅合并同一个紧凑占用连通块内的碎片。
    # 不按距离猜测两个桶，也不修改原始栅格或把灰色格清空。
    occupied,_=label(~g.free,np.ones((3,3)))
    occupied_slices=find_objects(occupied);groups={};fragment_merges=[]
    for ident,sl in enumerate(find_objects(labels),1):
        rows,cols=np.where(labels[sl]==ident);rows=rows+sl[0].start;cols=cols+sl[1].start
        ids=np.unique(occupied[rows,cols]);key=('dark',ident)
        if len(ids)==1 and ids[0]>0:
            halo=int(ids[0]);box=occupied_slices[halo-1]
            span=max(box[0].stop-box[0].start,box[1].stop-box[1].start)*g.res
            if span<=.60:key=('occupied',halo)
        groups.setdefault(key,[]).append((ident,rows,cols))
    # Compact disconnected occupied components surrounded by free space.
    # No nominal cone coordinates; no synthetic objects inserted into the map.
    for key,parts in groups.items():
        components=[p[0] for p in parts];ident=components[0]
        rows=np.concatenate([p[1] for p in parts]);cols=np.concatenate([p[2] for p in parts])
        span=(np.array([np.ptp(cols),np.ptp(rows)])+1)*g.res
        if not 3<=len(rows)<=150 or min(span)<.075 or max(span)>.50 or max(span)/min(span)>3:continue
        xy=(np.array([cols.mean(),rows.mean()])+.5)*g.res@g.rotation.T+g.origin
        radius=max(.28,float(np.linalg.norm(span)/2)+g.res)
        angles=np.linspace(0,2*math.pi,72,endpoint=False)
        ring=xy+radius*np.column_stack([np.cos(angles),np.sin(angles)])
        ij=g.ij(ring);inside=(ij[:,0]>=0)&(ij[:,1]>=0)&(ij[:,0]<g.shape[1])&(ij[:,1]<g.shape[0])
        clear=np.zeros(72,bool);clear[inside]=g.free[ij[inside,1],ij[inside,0]]
        if clear.mean()<.95:continue
        candidates.append(dict(component=ident,components=components,xy=xy.tolist(),cells=len(rows),span_m=span.tolist(),free_ring_fraction=float(clear.mean()),source='map_component'))
        if len(components)>1:fragment_merges.append(dict(components=components,occupied_component=key[1],xy=xy.tolist(),reason='same_compact_occupied_component'))
    candidates.sort(key=lambda c:-float(np.array(c['xy'])@forward))
    targets=[]
    if len(candidates)==2:
        for c,name,side in zip(candidates,['first','second'],[-turn,turn]):
            targets.append(dict(id=name,xy=c['xy'],yaw=math.atan2(-forward[1],-forward[0]),side=side,source='observed',observation='occupied_map_component',component=c['component'],components=c['components']))
    poses=[[v['x'],v['y'],v['yaw_rad']] for v in [start,end]]
    return g,poses,targets,dict(candidates=candidates,components=n,fragment_merges=fragment_merges,start_clear=g.pose_clear(poses[0]),end_clear=g.pose_clear(poses[1]),start_adjustment=adjustments[0],end_adjustment=adjustments[1])
