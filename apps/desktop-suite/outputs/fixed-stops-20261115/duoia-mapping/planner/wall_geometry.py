"""按当前栅格墙面计算通道中心和软代价；不包含第一弯坐标或专用区域。"""
import math
import numpy as np
from geometry import wrap


def wall_distances(grid, pose):
    """沿车头左右方向到首个非自由格的距离，未知区同样作为边界。

    射线长度来自地图对角线，不预设通道宽度。减半格，避免高估空间。
    返回车体中心到左右边界距离；车身是否能放入仍由矩形检查决定。
    """
    p=np.asarray(pose,float);normal=np.array([-math.sin(p[2]),math.cos(p[2])])
    length=math.hypot(*grid.shape)*grid.res
    steps=np.arange(0.,length+grid.res/2,grid.res/2)
    result=[]
    for sign in (1.,-1.):
        ij=grid.ij(p[:2]+sign*steps[:,None]*normal)
        inside=(ij[:,0]>=0)&(ij[:,1]>=0)&(ij[:,0]<grid.shape[1])&(ij[:,1]<grid.shape[0])
        free=np.zeros(len(steps),bool);free[inside]=grid.free[ij[inside,1],ij[inside,0]]
        blocked=np.flatnonzero(~free)
        result.append(max(0.,float(steps[blocked[0]])-grid.res/2) if len(blocked) else length)
    return tuple(result)


def centered_pose(grid, pose):
    """只在同一横截面自由空间内选中心，不跨墙、不使用固定±偏移窗口。"""
    pose=np.asarray(pose,float);left,right=wall_distances(grid,pose)
    # 路口单个横截面可能穿过两个车道。沿通道射线直到当前地图的墙，
    # 对照同一连通直道的截面；长度完全由墙决定，不能限定一个固定区域。
    forward=np.array([math.cos(pose[2]),math.sin(pose[2])])
    front,back=wall_distances(grid,[*pose[:2],pose[2]-math.pi/2])
    for along in np.arange(-back,front+grid.res,2*grid.res):
        probe=np.r_[pose[:2]+along*forward,pose[2]]
        ij=grid.ij(probe[:2]);x,y=ij
        if 0<=x<grid.shape[1] and 0<=y<grid.shape[0] and grid.free[y,x] and grid.pose_clear(probe):
            l,r=wall_distances(grid,probe);left=min(left,l);right=min(right,r)
    normal=np.array([-math.sin(pose[2]),math.cos(pose[2])])
    target=(left-right)/2
    offsets=np.unique(np.r_[0.,target,np.arange(-right,left+grid.res/2,grid.res/2)])
    # 按横截面中心排序，然后检查车身和横向连线，防跨过角部墙体。
    for off in sorted(offsets,key=lambda v:(abs(v-target),abs(v))):
        candidate=np.r_[pose[:2]+off*normal,pose[2]]
        if grid.clear(np.array([pose,candidate])):
            return candidate.tolist(),dict(left_m=left,right_m=right,lateral_shift_m=float(off))
    raise ValueError('任务横截面没有与原路标连通的可容纳车身位置')


def boundary_cost(grid, route, comfort=.30):
    """沿整个车身外缘采样墙距，输出平均软惩罚，不改变占用栅格。

    comfort 是偏好净距而非禁行线；窄道可通过，硬约束只有真实车身扫掠。
    EDT 到栅格中心距离减半格对角线，防将墙格表面估得过远。
    """
    poses=np.asarray(route)[::max(1,round(.075/grid.cfg.path_spacing))]
    cfg=grid.cfg;c=np.cos(poses[:,2]);s=np.sin(poses[:,2]);samples=[]
    xs=np.linspace(-cfg.rear_extent,cfg.front_extent,5)
    for x in xs:
        for y in (-cfg.half_width,cfg.half_width):
            samples.append(poses[:,:2]+np.column_stack((x*c-y*s,x*s+y*c)))
    for y in (0.,):
        for x in (-cfg.rear_extent,cfg.front_extent):
            samples.append(poses[:,:2]+np.column_stack((x*c-y*s,x*s+y*c)))
    ij=grid.ij(np.vstack(samples));valid=(ij[:,0]>=0)&(ij[:,1]>=0)&(ij[:,0]<grid.shape[1])&(ij[:,1]<grid.shape[0])
    gaps=np.zeros(len(ij));gaps[valid]=np.maximum(0.,grid.distance[ij[valid,1],ij[valid,0]]-grid.res/math.sqrt(2))
    closest=gaps.reshape(len(samples),len(poses)).min(axis=0)
    return float(np.mean((np.maximum(0.,comfort-closest)/comfort)**2))
