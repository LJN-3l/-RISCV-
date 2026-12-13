"""轻量ROS跟踪适配器：外部定位提供TF，默认预览，不启动电机驱动。

Twist输出linear.x为电机PWM，angular.z为官方遥控协议角度；
只有--execute才发布/forward/pwm，需配套独占驱动及超时回中。
"""
import os
os.environ.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
import argparse,json,math,time,signal
from collections import deque
from pathlib import Path
import numpy as np
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent))
from route_package import load
from fixed_route_runtime import Runtime
from runtime import Observation
from mapped_route_policy import validate_manifest
from core import ForwardPWM,nearest
from feedback_clock import lookup_fresh_odom
from gyro_control import GyroSampleBuffer,rotate_angular_velocity
from fixed_route_stops import FixedRouteStops,load_vehicle_settings as load_settings
from tuning_runtime import TuningRuntime
from tracking_frame import TrackingFrame,compose
from localization_guard import LocalizationGuard
from startup_alignment import StartupAlignment
from crosswalk_gate import CrosswalkGate,Settings
from crosswalk_health import CrosswalkHealth
from traffic_route_gate import TrafficRouteGate
from finish_wall_stop import FinishWallStop
from wall_distance import scan_points
from ros_task_state import bind

def main():
 import rclpy
 from rclpy.node import Node
 from rclpy.signals import SignalHandlerOptions
 from geometry_msgs.msg import Twist
 from std_msgs.msg import String
 from sensor_msgs.msg import Imu
 from rclpy.qos import QoSProfile,ReliabilityPolicy,HistoryPolicy
 from tf2_ros import Buffer,TransformListener,TransformException
 p=argparse.ArgumentParser();p.add_argument('--package',required=True);p.add_argument('--execute',action='store_true')
 p.add_argument('--feedback-timeout',type=float,default=.25);p.add_argument('--base-frame',default='base_footprint');p.add_argument('--arm-file',type=Path)
 p.add_argument('--crosswalk',action='store_true');p.add_argument('--crosswalk-fraction',type=float,default=2/3);p.add_argument('--crosswalk-confidence',type=float,default=.4)
 p.add_argument('--traffic-light',action='store_true');p.add_argument('--light-confidence',type=float,default=.4)
 p.add_argument('--finish-wall-brake',action='store_true')
 p.add_argument('--fixed-stops',type=Path)
 a=p.parse_args()
 if a.fixed_stops and (a.crosswalk or a.traffic_light):raise ValueError('Fixed stops and vision stop modes are mutually exclusive')
 if not 0<a.crosswalk_fraction<=1 or not 0<a.crosswalk_confidence<=1 or not 0<a.light_confidence<=1:raise ValueError('Invalid vision thresholds')
 if a.traffic_light and not a.crosswalk:raise ValueError('Traffic light race logic requires crosswalk gate')
 if not 0<a.feedback_timeout<=2:raise ValueError('Invalid feedback timeout')
 grid,path,manifest=load(a.package);validate_manifest(path,manifest,grid.cfg)
 tuning=TuningRuntime(grid.cfg);grid.cfg=tuning.cfg
 runtime=Runtime(grid,path,manifest['tasks']);runtime.prepare()
 finish=FinishWallStop(grid,path) if a.finish_wall_brake else None
 fixed=FixedRouteStops(load_settings(a.fixed_stops,a.package)) if a.fixed_stops else None
 latest_scan=[None]
 rclpy.init(signal_handler_options=SignalHandlerOptions.NO);node=Node('forward_route_control')
 # TF gets a dedicated receiver; the control/IMU state remains single-threaded.
 tf_node=Node("forward_route_tf");buf=Buffer()
 listener=TransformListener(buf,tf_node,spin_thread=True);state_pub=bind(node,runtime)
 gyro_buffer=GyroSampleBuffer()
 def imu_observation(msg):
  received=time.monotonic()
  source_stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
  try:
   if not msg.header.frame_id:raise ValueError('unknown_imu_frame')
   if msg.angular_velocity_covariance[0]==-1:raise ValueError('angular_velocity_unavailable')
   vector=(msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z)
   if msg.header.frame_id==a.base_frame:
    quaternion=(0.,0.,0.,1.)
   else:
    tf=buf.lookup_transform(a.base_frame,msg.header.frame_id,rclpy.time.Time.from_msg(msg.header.stamp))
    q=tf.transform.rotation;quaternion=(q.x,q.y,q.z,q.w)
   rate=rotate_angular_velocity(vector,quaternion)[2]
   gyro_buffer.update(rate,source_stamp,received)
  except TransformException:
   gyro_buffer.update(None,source_stamp,received,valid=False,reason='unknown_imu_transform')
  except (ValueError,TypeError,OverflowError) as exc:
   gyro_buffer.update(None,source_stamp,received,valid=False,reason=str(exc))
 imu_qos=QoSProfile(history=HistoryPolicy.KEEP_LAST,depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
 node.create_subscription(Imu,'/IMU_data',imu_observation,imu_qos)
 command=node.create_publisher(Twist,'/forward/pwm' if a.execute else '/forward/preview_pwm',1)
 status=node.create_publisher(String,'/forward/control_status',1);pwm=ForwardPWM(grid.cfg)
 gate=CrosswalkGate(Settings(lower_fraction=a.crosswalk_fraction,confidence=a.crosswalk_confidence)) if a.crosswalk else None
 health=CrosswalkHealth(time.monotonic()) if gate else None
 traffic=TrafficRouteGate(a.light_confidence) if a.traffic_light else None
 from pause_resume_correction import PauseResumeCorrection
 correction=PauseResumeCorrection(node,buf,path,a.base_frame) if gate else None
 startup=StartupAlignment(node,buf,grid,path[0,:3],a.base_frame)
 stop_steering=[0.];tracking_frame=TrackingFrame()
 guard=LocalizationGuard(brake_enabled=bool(a.crosswalk or a.fixed_stops or a.finish_wall_brake))
 # Scan anchors use the SAME fixed route/odom alignment as tracking. Reading a
 # live map/base pose here would otherwise reintroduce AMCL through stop scans.
 def aligned_scan_pose(stamp):
  odom=buf.lookup_transform('odom',a.base_frame,rclpy.time.Time.from_msg(stamp))
  v=odom.transform.translation;q=odom.transform.rotation
  theta=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
  return tracking_frame.pose([v.x,v.y,theta])
 if correction:correction.pose_provider=aligned_scan_pose
 mode_pub=node.create_publisher(String,'/forward/test_vision_mode',1) if traffic else None
 if traffic:
  def traffic_observation(msg):
   try:traffic.observe(json.loads(msg.data),time.monotonic())
   except (ValueError,TypeError):pass
  # Preserve short green detections while scan matching runs in the worker;
  # the gate still rejects stale or out-of-order observation timestamps.
  node.create_subscription(String,'/forward/traffic_light_observations',traffic_observation,10)
 if fixed:
  def fixed_green_observation(msg):
   try:fixed.observe_green(json.loads(msg.data),time.monotonic())
   except (ValueError,TypeError):pass
  node.create_subscription(String,'/forward/traffic_light_observations',fixed_green_observation,10)
 if gate:
  def crosswalk_observation(msg):
   try:
    value=json.loads(msg.data);now=time.monotonic()
    if not isinstance(value,dict) or health.state=='DISABLED' or (traffic and traffic.phase!='INACTIVE'):return
    accepted=gate.observe(value,now);health.observe(value,accepted,now)
   except (ValueError,TypeError):pass
  node.create_subscription(String,'/forward/crosswalk_observations',crosswalk_observation,1)
 from sensor_msgs.msg import LaserScan
 from rclpy.qos import qos_profile_sensor_data
 node.create_subscription(LaserScan,'/scan',lambda msg:latest_scan.__setitem__(0,msg),qos_profile_sensor_data)
 samples=deque();last=[time.monotonic()];last_status=[0.];last_reason=[None];ending=[False]
 def stop_signal(*_):ending[0]=True
 for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP,signal.SIGTSTP):signal.signal(sig,stop_signal)
 def observe(message):
  try:
   o=Observation(**json.loads(message.data));runtime.observe(o,node.get_clock().now().nanoseconds/1e9)
  except (ValueError,TypeError,KeyError):node.get_logger().warning('Invalid cone observation')
 node.create_subscription(String,'/forward/cone_observations',observe,1)
 def lidar(message):
  try:
   data=json.loads(message.data);now=node.get_clock().now().nanoseconds/1e9
   points=np.asarray(data['points'],float)
   if not 0<=now-data['stamp']<=.3 or points.ndim!=2 or points.shape[1]!=2 or len(points)>30 or not np.isfinite(points).all():return
   runtime.observe_lidar(points.tolist(),now)
  except (ValueError,TypeError,KeyError):node.get_logger().warning('Invalid lidar candidates')
 node.create_subscription(String,'/forward/lidar_candidates',lidar,1)

 def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
 def publish(motor,steering):
  servo=float(np.clip(1500+1300*steering,grid.cfg.servo_pwm_min,grid.cfg.steering_left_pwm))
  msg=Twist();msg.linear.x=float(motor);msg.angular.z=(2500-servo)*180/2000;command.publish(msg)
 def tick():
  nonlocal pwm
  wall=time.monotonic();dt=min(.1,max(.001,wall-last[0]));last[0]=wall
  now=node.get_clock().now().nanoseconds/1e9;reason='tracking';feedback_error=None;pose=None;speed=0.;angle=0.;target=0.;stamp=None;map_stamp=None;
  active=a.arm_file is None or a.arm_file.exists()
  odom_pose=None;live_alignment=None;live_pose=None;live_map_error=None
  try:
   odom,stamp,now=lookup_fresh_odom(buf,node.get_clock(),rclpy.time.Time(),a.base_frame,a.feedback_timeout)
   v=odom.transform.translation;theta=yaw(odom.transform.rotation)
   odom_pose=[v.x,v.y,theta]
   # Live AMCL is diagnostic while driving; it is only required for startup
   # and the existing explicit stopped-correction acknowledgement.
   try:
    tf=buf.lookup_transform('map','odom',rclpy.time.Time())
    map_stamp=tf.header.stamp.sec+tf.header.stamp.nanosec/1e9
    if map_stamp!=0 and not -.5<=now-map_stamp<.75:raise ValueError('map_transform_stale')
    offset=tf.transform.translation;heading=yaw(tf.transform.rotation)
    live_alignment=[offset.x,offset.y,heading];live_pose=compose(live_alignment,odom_pose)
   except (TransformException,ValueError) as exc:
    live_map_error=str(exc);live_alignment=None;live_pose=None
   if not tracking_frame.started:
    if not startup.poll(latest_scan[0],odom_pose,live_pose,now):raise ValueError('startup_alignment_pending')
    tracking_frame.startup(live_alignment,map_stamp,False)
    tracking_frame.startup(live_alignment,map_stamp,active)
    if tracking_frame.started:startup.state='LATCHED'
   if not samples or stamp>samples[-1][0]:samples.append((stamp,v.x,v.y))
   while len(samples)>2 and stamp-samples[0][0]>.25:samples.popleft()
   elapsed=stamp-samples[0][0]
   if elapsed>.02:speed=((v.x-samples[0][1])*math.cos(theta)+(v.y-samples[0][2])*math.sin(theta))/elapsed
   pose=tracking_frame.pose(odom_pose)
   if not np.isfinite([*pose,speed]).all():raise ValueError('feedback_nonfinite')
   if a.arm_file is not None and not a.arm_file.exists():reason='ready';target=0.;angle=0.
   # Route progress is updated only AFTER stop gates and the one-shot correction.
   if runtime.tracker.done:reason='finished' if runtime.mission_finished else 'tasks_incomplete'
  except (TransformException,ValueError) as exc:
   reason='feedback_unavailable';feedback_error=str(exc);runtime.tracker.speed=0.;runtime.tracker.steer=0.
  feedback_valid=pose is not None and reason!='feedback_unavailable'
  route_blocked=bool(guard.fault);resume_cycle=False
  if correction:correction.refresh()
  def poll_correction(gate_state,allow_publish=True):
   # WAIT_AMCL verifies the raw TF acknowledgement; all deviation checks and
   # normal local resumes stay in the fixed tracking frame.
   check_pose=live_pose if correction.state=='WAIT_AMCL' else pose
   correction.poll(gate_state,check_pose,wall,allow_publish=allow_publish)
   if feedback_valid and correction.state=='DONE' and correction.ack:
    try:
     accepted=tracking_frame.accept_stop_correction(
      context=correction.context,sequence=correction.sequence,state=correction.state,
      ack=correction.ack,result=correction.result,held=gate_state=='HOLD',
      alignment=live_alignment,stamp=map_stamp,odometry=odom_pose)
     if accepted:correction.log('tracking_alignment_latched',**tracking_frame.status())
    except ValueError as exc:correction.fail(str(exc))
  if gate:
   previous_gate=gate.state
   cross_active=traffic is None or traffic.phase=='INACTIVE'
   if cross_active:health.tick(wall)
   interrupted_stop=health.state=='DISABLED' and gate.state in ('STOPPING','HOLD')
   if health.state=='DISABLED':gate.disable(wall,speed)
   frame=gate.frame;vision_fresh=frame is not None and 0<=wall-frame['stamp']<=gate.cfg.max_frame_age
   target,pwm,blocked=gate.control(runtime,pwm,target,speed,wall,dt,active=active,feedback_valid=feedback_valid,vision_ready=vision_fresh and correction.ready)
   if previous_gate=='SEARCH' and gate.state=='STOPPING':
    stop_steering[0]=runtime.tracker.steer
    correction.begin(runtime.tracker.index,wall)
    pwm=ForwardPWM(grid.cfg);runtime.tracker.speed=0.
   if cross_active:poll_correction(gate.state)
   route_blocked=blocked or (active and cross_active and health.state=='WARMUP')
   resume_cycle=gate.resumed
   if gate.resumed and correction.result:
    runtime.tracker.index=correction.result['route_index']
    runtime.tracker.steer=0.
    runtime.tracker.diagnostics={}
   if blocked:
    angle=stop_steering[0] if gate.state=='STOPPING' else 0.
   if blocked and reason!='feedback_unavailable':reason='crosswalk_'+gate.state.lower()
   # Old frames cannot trigger a stop, but do not repeatedly reset route speed.
   if interrupted_stop:
    target=0.;runtime.tracker.speed=0.;pwm=ForwardPWM(grid.cfg);route_blocked=True
   if active and cross_active and health.state=='WARMUP':
    target=0.;runtime.tracker.speed=0.
    if reason not in ('feedback_unavailable','finished','tasks_incomplete'):reason='crosswalk_startup_wait'
  if traffic:
   if gate.completed>0 and traffic.phase=='INACTIVE':traffic.activate(wall)
   if traffic.phase!='INACTIVE':
    mode_pub.publish(String(data='traffic_light'))
    previous_traffic=traffic.phase
    traffic_blocked=traffic.control(wall,speed,dt,active=active and not runtime.tracker.done,
                                    feedback_valid=feedback_valid,pose_ready=correction.ready)
    if previous_traffic=='APPROACH_RED' and traffic.phase=='WAIT_GREEN':
     stop_steering[0]=runtime.tracker.steer
     correction.begin(runtime.tracker.index,wall,context='traffic_light')
     pwm=ForwardPWM(grid.cfg);runtime.tracker.speed=0.
    if traffic.phase=='WAIT_GREEN':
     poll_correction('HOLD' if traffic.settled else 'STOPPING',
                     allow_publish=traffic.green_waiting_for_correction)
    if traffic_blocked:
     route_blocked=True
     target=0.;runtime.tracker.speed=0.
     angle=stop_steering[0] if not traffic.brake.brake_finished else 0.
     if reason not in ('feedback_unavailable','finished','tasks_incomplete'):reason='traffic_'+traffic.phase.lower()
     if traffic.settled and correction.state not in ('IDLE','DONE') and feedback_valid:
      reason='traffic_pose_correction_'+correction.state.lower()
    if traffic.released:
     resume_cycle=True
     pwm=ForwardPWM(grid.cfg);runtime.tracker.speed=0.;runtime.tracker.steer=0.;target=0.
     if correction.result:
      runtime.tracker.index=correction.result['route_index'];runtime.tracker.diagnostics={}
     if reason not in ('feedback_unavailable','finished','tasks_incomplete'):reason='traffic_green_resume'
  if correction and correction.state not in ('IDLE','DONE') and gate.state not in ('SEARCH','CLEARING','DISABLED'):
   route_blocked=True
   if gate.state=='HOLD' and feedback_valid:reason='crosswalk_pose_correction_'+correction.state.lower()
  if fixed:
   if feedback_valid and not fixed.blocked:
    projected=nearest(runtime.tracker.path,pose,runtime.tracker.index,80)
    progress=float(runtime.tracker.s[projected])
   else:progress=fixed.progress
   was_blocked=fixed.blocked
   blocked=fixed.tick(wall,speed,progress,active=active,feedback_valid=feedback_valid)
   if blocked:
    route_blocked=True;target=0.;angle=0.;runtime.tracker.speed=0.;runtime.tracker.steer=0.
    if not was_blocked:pwm=ForwardPWM(grid.cfg)
    if feedback_valid:reason='fixed_'+fixed.phase.lower()
   if fixed.released:
    resume_cycle=True;target=0.;angle=0.;runtime.tracker.speed=0.;runtime.tracker.steer=0.;pwm=ForwardPWM(grid.cfg)
    reason='fixed_resume'
  if feedback_valid and active and not route_blocked and not resume_cycle and not runtime.tracker.done and not (finish and finish.latched):
   pose=tracking_frame.pose(odom_pose)
   runtime.tracker.set_gyro(gyro_buffer.snapshot(now,wall,tau=grid.cfg.gyro_filter_tau,timeout=grid.cfg.gyro_timeout))
   runtime.tracker.light_brake_s = fixed.cfg['light_trigger_m'] if fixed and fixed.phase=='DRIVE_LIGHT' else None
   target,angle=runtime.tick(pose,speed,now,dt)
   if runtime.tracker.done:reason='finished' if runtime.mission_finished else 'tasks_incomplete'
  else:
   target=0.;runtime.tracker.speed=0.
   gyro_reason=('invalid_pose' if not feedback_valid else 'unarmed' if not active else
                'done' if runtime.tracker.done else 'resume_cycle' if resume_cycle else 'stop_gate')
   runtime.tracker.clear_gyro(gyro_reason,output=angle);gyro_buffer.reset_filter()
  if finish:
   remaining=float(runtime.tracker.s[-1]-runtime.tracker.s[runtime.tracker.index])
   if not finish.latched and active and feedback_valid and not route_blocked and not resume_cycle and finish.eligible(pose,remaining):
    scan=latest_scan[0]
    if scan is not None:
     scan_stamp=scan.header.stamp.sec+scan.header.stamp.nanosec/1e9
     if scan_stamp!=finish.last_scan_stamp and 0<=now-scan_stamp<=.25:
      try:
       tf=buf.lookup_transform(a.base_frame,scan.header.frame_id,rclpy.time.Time())
       translation=tf.transform.translation
       data=dict(ranges=scan.ranges,angle_min=scan.angle_min,angle_increment=scan.angle_increment,
                 range_min=scan.range_min,range_max=scan.range_max)
       finish.observe(scan_points(data,(translation.x,translation.y),yaw(tf.transform.rotation)),
                      wall-(now-scan_stamp),scan_stamp)
      except (TransformException,ValueError,TypeError):
       finish.fit=None # Missing TF/wall does not change legacy route behaviour.
   finish.update(wall,pose,speed,remaining,active=active,feedback_valid=feedback_valid,
                 route_allowed=not route_blocked and not resume_cycle and (fixed is None or fixed.phase=='PASSED'))
   if finish.latched:
    target=0.;angle=0.;runtime.tracker.speed=0.;runtime.tracker.steer=0.
    runtime.tracker.clear_gyro('finish_braking');gyro_buffer.reset_filter()
    runtime.tracker.done=finish.done
    reason=('finished' if runtime.mission_finished else 'tasks_incomplete') if finish.done else 'finish_wall_'+finish.state.lower()
  # Apply an entire validated profile only after a confirmed stationary window.
  # No seek, task reset, route replacement, brake change or motion command.
  braking=bool((gate and gate.brake_since is not None and not gate.brake_finished) or
               (traffic and traffic.brake.brake_since is not None and not traffic.brake.brake_finished) or
               (finish and finish.latched and not finish.done) or (fixed and fixed.blocked))
  if tuning.poll(wall,speed=speed,target=target,feedback_valid=feedback_valid,
                 braking=braking,correction_busy=bool(correction and not correction.ready)):
   grid.cfg=tuning.cfg;runtime.tracker.cfg=tuning.cfg
   runtime.tracker.method=tuning.cfg.tracking_method
   runtime.tracker.speed=0.;runtime.tracker.steer=0.;pwm=ForwardPWM(tuning.cfg)
   target=0.;angle=0.
   runtime.tracker.clear_gyro('tuning_applied');gyro_buffer.reset_filter()
  motor=pwm.step(target,speed,wall,dt)
  if gate:motor=gate.motor_pwm(motor,wall,speed,active=active,feedback_valid=pose is not None and reason!='feedback_unavailable')
  if traffic:motor=traffic.apply_brake(motor,wall,speed,active=active and not runtime.tracker.done,
                                       feedback_valid=pose is not None and reason!='feedback_unavailable')
  if fixed:motor=fixed.motor_pwm(motor,wall,speed,active=active,feedback_valid=feedback_valid)
  if finish:motor=finish.motor_pwm(motor,wall,speed,active=active,feedback_valid=feedback_valid)
  path_error=0.
  if feedback_valid:
   index=nearest(runtime.tracker.path,pose,runtime.tracker.index,80)
   path_error=float(np.linalg.norm(runtime.tracker.path[index,:2]-pose[:2]))
  if active and not feedback_valid and guard.history:guard.trip('odometry_unavailable',wall,0.)
  guard.update(wall,stamp,pose,path_error,speed,active and feedback_valid and target>0 and not route_blocked)
  if guard.fault:
   target=0.;angle=0.;runtime.tracker.speed=0.;runtime.tracker.steer=0.
   runtime.tracker.clear_gyro('localization_fault');gyro_buffer.reset_filter()
   motor=guard.motor(motor,wall,speed,active,feedback_valid);reason='localization_fault'
  if not tracking_frame.started:
   motor=grid.cfg.motor_neutral;angle=0.;target=0.
   if startup.state=='FAILED':reason='startup_alignment_failed'
  publish(motor,angle)
  if reason!=last_reason[0] or wall-last_status[0]>.2 or (gate and gate.events) or (traffic and traffic.events) or (finish and finish.events) or (fixed and fixed.events):
   if feedback_valid:pose=tracking_frame.pose(odom_pose)
   last_reason[0]=reason;last_status[0]=wall;status.publish(String(data=json.dumps(dict(startup_alignment=startup.status(),localization_guard=guard.status(),fixed_stops=fixed.status(wall) if fixed else None,fixed_stop_events=fixed.drain_events() if fixed else [],finish_wall=finish.status() if finish else None,finish_wall_events=finish.drain_events() if finish else [],tuning=tuning.status(),ros_stamp=now,monotonic_stamp=wall,odom_stamp=stamp,map_transform_stamp=tracking_frame.stamp,map_transform_live_stamp=map_stamp,reason=reason,feedback_error=feedback_error,pose=pose,pose_source='latched_odom',map_pose_live=live_pose,map_to_odom_live=live_alignment,map_feedback_error=live_map_error,tracking_frame=tracking_frame.status(),speed=speed,target=target,steering=angle,motor_pwm=motor,speed_control=pwm.diagnostics,execute=a.execute,task_state=runtime.task_state(),tracking=runtime.tracker.diagnostics,crosswalk=gate.status(wall) if gate else None,crosswalk_vision=health.status(wall) if health else None,crosswalk_events=gate.drain_events() if gate else [],traffic_light=traffic.status(wall) if traffic else None,traffic_events=traffic.drain_events() if traffic else [],stop_correction=correction.status() if correction else None,odom_pose=odom_pose if feedback_valid else None,map_to_odom=tracking_frame.alignment if feedback_valid else None))))
 node.create_timer(1/grid.cfg.control_hz,tick)
 try:
  while not ending[0]:rclpy.spin_once(node,timeout_sec=.05)
 finally:
  for _ in range(6):publish(grid.cfg.motor_neutral,0.);time.sleep(.02)
  startup.close()
  if correction:correction.close()
  listener.unregister();listener.executor.shutdown();listener.dedicated_listener_thread.join(timeout=2.)
  tf_node.destroy_node();node.destroy_node();rclpy.try_shutdown();runtime.close()

if __name__=='__main__':main()
