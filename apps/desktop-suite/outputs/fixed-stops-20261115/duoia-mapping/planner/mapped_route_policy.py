"""带桶建图固定寻迹包：电脑和车端共用的轻量任务校验。"""
import math
import numpy as np
POLICY='mapped_cones_fixed_route_v1'

def validate_manifest(path,manifest,cfg):
    if manifest.get('navigation_policy')!=POLICY:
        raise ValueError('需要带桶建图的新整段路线包；请重新运行电脑端 mapping.ps1 -Resume')
    tasks=manifest.get('tasks',[])
    if len(tasks)!=2 or [t['id'] for t in tasks]!=['first','second']:
        raise ValueError('路线必须包含按顺序的两个绕桶任务')
    if tasks[0]['side'] not in (-1,1) or tasks[1]['side']!=-tasks[0]['side']:
        raise ValueError('两个桶必须交替侧绕行')
    if manifest.get('controller')!='predictive_pp_speed_pi':raise ValueError('Unsupported fixed controller')
    last=-1.;proof=[]
    for t in tasks:
        if t.get('source')!='occupied_map_component':raise ValueError('禁止把比例先验当作地图桶位')
        xy=np.asarray(t['nominal_xy']);yaw=t['yaw'];axis=np.array([math.cos(yaw),math.sin(yaw)])
        a=(path[:,:2]-xy)@axis;b=(path[:,:2]-xy)@np.array([-axis[1],axis[0]])*t['side']
        found=None
        for i in np.flatnonzero((a[:-1]<-1e-8)&(a[1:]>=-1e-8)):
            u=float(np.clip(-a[i]/(a[i+1]-a[i]),0,1));lat=float(b[i]+u*(b[i+1]-b[i]))
            if i+u>last and lat>=cfg.half_width+cfg.cone_radius and math.cos(path[i,2]-yaw)>.5 and np.any(a[i+1:]>cfg.rear_extent+cfg.cone_radius):
                found=dict(id=t['id'],index=float(i+u),lateral_m=lat);last=i+u;break
        if found is None:raise ValueError('完整路线不满足规定绕行侧/任务顺序: '+t['id'])
        proof.append(found)
    return proof
