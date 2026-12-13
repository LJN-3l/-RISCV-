"""图像YOLO+同期激光融合。仅发布观测，无电机接口。"""
import os
os.environ.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
import argparse,json,math,sys
from collections import deque
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parent;sys.path.insert(0,str(ROOT/'vision'))
from vision_fusion import associate
from route_package import load

def clusters(points,grid):
 # 在地图坐标下剔除已知墙，按相邻束分段；车端不建立全局障碍搜索树。
 if not len(points):return []
 gaps,_=grid.tree.query(points);groups=[];current=[]
 for point,gap in zip(points,gaps):
  if gap<.15:
   if current:groups.append(current);current=[]
   continue
  if current and np.linalg.norm(point-current[-1])>.16:groups.append(current);current=[]
  current.append(point)
 if current:groups.append(current)
 result=[]
 for group in groups:
  pts=np.asarray(group)
  if len(pts)>=2 and np.linalg.norm(np.ptp(pts,axis=0))<.5:result.append(np.mean(pts,axis=0))
 return result

def main():
 import cv2,rclpy
 from rclpy.node import Node
 from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy,ReliabilityPolicy
 from sensor_msgs.msg import Image,CameraInfo,LaserScan
 from std_msgs.msg import String
 from tf2_ros import Buffer,TransformListener
 from cv_bridge import CvBridge
 from cone_detector import ConeDetector
 from latest_worker import LatestWorker
 from roi_detector import project_cone_roi,consistent_with_projection
 p=argparse.ArgumentParser();p.add_argument('--package',required=True);p.add_argument('--image',default='/camera/image_raw');p.add_argument('--info',default='/camera/camera_info');p.add_argument('--threads',type=int,default=1);p.add_argument('--model',type=Path,required=True);p.add_argument('--roi',action='store_true');p.add_argument('--cone-height',type=float,default=.63);p.add_argument('--ground-z',type=float,default=0.);a=p.parse_args()
 grid,path,manifest=load(a.package);tasks=manifest['tasks'];cv2.setNumThreads(1);rclpy.init();node=Node('forward_cone_observations');bridge=CvBridge();buf=Buffer();listener=TransformListener(buf,node)
 clock=lambda:node.get_clock().now().nanoseconds/1e9
 detector=ConeDetector(a.model,confidence=.45 if a.roi else .35,threads=a.threads)
 worker=LatestWorker(detector.detect,hz=5,clock=clock).start();scans=deque(maxlen=12);frames={};cal=[None];round_robin=[0];pub=node.create_publisher(String,'/forward/cone_observations',1)
 status=node.create_publisher(String,'/forward/vision_status',1)
 active={t['id'] for t in tasks};stopped=[False];health={'last_image':None,'last_scene':None,'error':None}
 def task_state(message):
  try:state=json.loads(message.data);completed=set(state['completed'])
  except (ValueError,KeyError,TypeError):return
  active.difference_update(completed)
  if not active and not stopped[0]:
   stopped[0]=True;frames.clear();worker.close()
   status.publish(String(data=json.dumps(dict(detector_enabled=False,reason='all_cone_tasks_completed'))))
 qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
 node.create_subscription(String,'/forward/cone_task_state',task_state,qos)
 def stamp(m):return m.header.stamp.sec+m.header.stamp.nanosec/1e9
 def camera(m):
  if stopped[0] or cal[0] is None:return
  if len(frames)>20:frames.pop(next(iter(frames)))
  t=stamp(m);info=cal[0];health['last_image']=t
  if m.width!=info.width or m.height!=info.height:return
  k=np.array(info.k).reshape(3,3);d=np.array(info.d)
  if info.distortion_model not in ('plumb_bob','rational_polynomial'):return
  frame=bridge.imgmsg_to_cv2(m,'bgr8');frame=cv2.undistort(frame,k,d)
  roi=(0,0,m.width,m.height)
  if a.roi:
   if not scans:return
   sm=min(scans,key=lambda v:abs(stamp(v)-t))
   if abs(stamp(sm)-t)>.12:return
   try:
    objects,rc,tc=scene_objects(sm,m.header.frame_id,t)
   except Exception as exc:health['error']=str(exc);return
   health['last_scene']=t;health['error']=None
   eligible=[]
   for obj in objects:
    if not any(math.dist(obj,task['nominal_xy'])<=task['association_radius'] for task in tasks if task['id'] in active):continue
    crop=project_cone_roi(obj,rc,tc,k,(m.width,m.height),cone_radius=grid.cfg.cone_radius,cone_height=a.cone_height,ground_z=a.ground_z)
    if crop is not None:eligible.append(crop)
   if not eligible:return
   roi=eligible[round_robin[0]%len(eligible)];round_robin[0]+=1
  # 保存采集时刻的雷达消息，推理期间环形缓存更新也不会丢失配对。
  paired=min(scans,key=lambda v:abs(stamp(v)-t)) if scans else None
  frames[t]=(m.header.frame_id,k,roi,paired)
  x,y,w,h=roi;worker.submit(frame[y:y+h,x:x+w],t)
 def info(m):cal[0]=m
 def scan(m):scans.append(m)
 node.create_subscription(Image,a.image,camera,qos_profile_sensor_data);node.create_subscription(CameraInfo,a.info,info,qos_profile_sensor_data);node.create_subscription(LaserScan,'/scan',scan,qos_profile_sensor_data)
 def rotation(q):
  x,y,z,w=q.x,q.y,q.z,q.w
  return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
 def transform(frame,t):
  tf=buf.lookup_transform('map',frame,rclpy.time.Time(nanoseconds=int(t*1e9)))
  v=tf.transform.translation;return rotation(tf.transform.rotation),np.array([v.x,v.y,v.z])
 def scene_objects(sm,camera_frame,t):
  rs,ts=transform(sm.header.frame_id,stamp(sm));rc,tc=transform(camera_frame,t)
  rr=np.asarray(sm.ranges);angles=sm.angle_min+np.arange(len(rr))*sm.angle_increment;valid=np.isfinite(rr)&(rr>max(.15,sm.range_min))&(rr<min(4.,sm.range_max))
  xyz=np.column_stack([rr[valid]*np.cos(angles[valid]),rr[valid]*np.sin(angles[valid]),np.zeros(valid.sum())]);world=xyz@rs.T+ts
  return clusters(world[:,:2],grid),rc,tc
 def tick():
  if stopped[0]:return
  result=worker.take()
  if result is None or not scans:return
  t=result['capture_time'];saved=frames.get(t)
  if saved is None:return
  sm=saved[3]
  if sm is None or abs(stamp(sm)-t)>.12:return
  try:
   objects,rc,tc=scene_objects(sm,saved[0],t)
  except Exception:return # 等待真实采集时刻的TF，不能拿当前TF伪装同步。
  forward=rc[:,2];yaw=math.atan2(forward[1],forward[0])
  c,s=math.cos(yaw),math.sin(yaw);local=(np.asarray(objects).reshape(-1,2)-tc[:2])@np.array([[c,-s],[s,c]])
  status.publish(String(data=json.dumps(dict(capture_time=t,age=clock()-t,inference_ms=result['inference_ms'],roi=saved[2],detections=len(result['detections'])))))
  for detection in result['detections']:
   detection=dict(detection);x,y,_,_=saved[2];bx,by,bw,bh=detection['box_xywh'];u,v=detection['base_pixel'];detection['box_xywh']=[bx+x,by+y,bw,bh];detection['base_pixel']=[u+x,v+y]
   o=associate(detection,saved[1],local,t,stamp(sm),[tc[0],tc[1],yaw],[task for task in tasks if task['id'] in active],clock())
   if o is not None:
    expected=project_cone_roi(o.xy,rc,tc,saved[1],(cal[0].width,cal[0].height),cone_radius=grid.cfg.cone_radius,cone_height=a.cone_height,ground_z=a.ground_z,padding_m=0.)
    if consistent_with_projection(detection,expected,(cal[0].width,cal[0].height)):pub.publish(String(data=json.dumps(o.__dict__)))
 def heartbeat():
  now=clock()
  status.publish(String(data=json.dumps(dict(detector_enabled=not stopped[0],remaining=sorted(active),image_age=None if health['last_image'] is None else now-health['last_image'],scene_age=None if health['last_scene'] is None else now-health['last_scene'],error=worker.error or health['error']))))
 node.create_timer(1.,heartbeat)
 node.create_timer(.02,tick)
 try:rclpy.spin(node)
 except KeyboardInterrupt:pass
 finally:worker.close();node.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
