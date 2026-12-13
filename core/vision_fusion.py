"""标定后图像框提供角度，时间对齐的雷达簇提供距离；不根据颜色猜绕行侧。"""
import math
import numpy as np
from geometry import wrap
from runtime import Observation

def associate(detection,k,clusters_camera,capture_time,scan_time,camera_pose,tasks,now,max_age=.65):
    # clusters_camera: 相机原点、x前y左平面中的雷达簇中心，不能直接传原始雷达坐标。
    if not 0<=now-capture_time<=max_age or abs(scan_time-capture_time)>.12:return None
    if detection.get('color') not in ('red','blue') or detection.get('confidence',0)<.35:return None
    k=np.asarray(k,float);points=np.asarray(clusters_camera,float)
    if k.shape!=(3,3) or not np.isfinite(k).all() or k[0,0]<=0:return None
    if points.ndim!=2 or points.shape[1]!=2 or not np.isfinite(points).all():return None
    u,_=detection['base_pixel'];bearing=-math.atan2(u-k[0,2],k[0,0])
    x,y,w,h=detection['box_xywh'];half=max(math.radians(2),math.atan2(w/2,k[0,0]))
    matches=[]
    for point in points:
        distance=float(np.linalg.norm(point));err=abs(wrap(math.atan2(point[1],point[0])-bearing))
        if .2<distance<4 and point[0]>0 and err<half:matches.append((err,point))
    # 同方向有多个簇时不把远墙或近处其他物体冒认成桶。
    if len(matches)!=1:return None
    local=matches[0][1];px,py,yaw=camera_pose;c,s=math.cos(yaw),math.sin(yaw)
    world=(px+c*local[0]-s*local[1],py+s*local[0]+c*local[1])
    candidates=[t for t in tasks if math.dist(world,t['nominal_xy'])<=t['association_radius']]
    if len(candidates)!=1:return None
    return Observation(candidates[0]['id'],capture_time,world,float(detection['confidence']),detection['color'],True)
