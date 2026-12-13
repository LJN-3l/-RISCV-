"""官方内参、V4L2相机到ROS；单采集线程，永远只取最新帧。"""
import argparse,json,time,threading,math
from pathlib import Path
def main():
 import cv2,yaml,rclpy
 from sensor_msgs.msg import Image,CameraInfo
 from geometry_msgs.msg import TransformStamped
 from tf2_ros import StaticTransformBroadcaster
 from cv_bridge import CvBridge
 from rclpy.qos import qos_profile_sensor_data
 p=argparse.ArgumentParser();p.add_argument('--config',type=Path,required=True);a=p.parse_args()
 cfg=json.loads(a.config.read_text());cal=yaml.safe_load(Path(cfg['camera_calibration']).read_text())
 cv2.setNumThreads(1);cap=cv2.VideoCapture(cfg['camera_device'],cv2.CAP_V4L2)
 if not cap.isOpened():raise RuntimeError('Cannot open camera')
 cap.set(cv2.CAP_PROP_FRAME_WIDTH,cal['image_width']);cap.set(cv2.CAP_PROP_FRAME_HEIGHT,cal['image_height']);cap.set(cv2.CAP_PROP_BUFFERSIZE,1)
 rclpy.init();node=rclpy.create_node('forward_camera');bridge=CvBridge();latest=[None];lock=threading.Lock();stop=threading.Event()
 pub=node.create_publisher(Image,'/camera/image_raw',qos_profile_sensor_data);info=node.create_publisher(CameraInfo,'/camera/camera_info',qos_profile_sensor_data)
 tf=TransformStamped();tf.header.frame_id='base_footprint';tf.child_frame_id='camera_optical_frame';tf.header.stamp=node.get_clock().now().to_msg()
 tf.transform.translation.x=float(cfg.get('camera_offset_x',.07));tf.transform.translation.z=float(cfg.get('camera_height',.20))
 # 水平相机：光学x右、y下、z前。只接受已确认的水平安装。
 if abs(float(cfg.get('camera_pitch_down',0)))>1e-6:raise ValueError('Camera mount pitch requires calibrated optical TF')
 tf.transform.rotation.x=-.5;tf.transform.rotation.y=.5;tf.transform.rotation.z=-.5;tf.transform.rotation.w=.5
 broadcaster=StaticTransformBroadcaster(node);broadcaster.sendTransform(tf)
 def capture():
  while not stop.is_set():
   ok,frame=cap.read()
   if ok:
    with lock:latest[0]=(node.get_clock().now().to_msg(),frame)
   else:stop.wait(.03)
 thread=threading.Thread(target=capture,daemon=True);thread.start()
 def tick():
  with lock:item=latest[0];latest[0]=None
  if item is None:return
  stamp,frame=item
  if frame.shape[:2]!=(cal['image_height'],cal['image_width']):raise RuntimeError('Camera resolution differs from calibration')
  msg=bridge.cv2_to_imgmsg(frame,'bgr8');msg.header.frame_id='camera_optical_frame';msg.header.stamp=stamp
  ci=CameraInfo();ci.header=msg.header;ci.width=cal['image_width'];ci.height=cal['image_height'];ci.distortion_model=cal['distortion_model'];ci.k=cal['camera_matrix']['data'];ci.d=cal['distortion_coefficients']['data'];ci.r=cal['rectification_matrix']['data'];ci.p=cal['projection_matrix']['data']
  info.publish(ci);pub.publish(msg)
 node.create_timer(.2,tick)
 try:rclpy.spin(node)
 except KeyboardInterrupt:pass
 finally:stop.set();cap.release();thread.join(timeout=2);node.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
