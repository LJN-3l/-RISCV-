from brake_driver import driver_command
"""正式候选的单一进程管理入口。只停止本轮子进程；Ctrl+C回中。"""
import argparse,json,math,os,signal,subprocess,time,fcntl
from pathlib import Path
from route_package import load
from tuning_runtime import TuningRuntime
from mapped_route_policy import validate_manifest
HERE=Path(__file__).resolve().parent

def publish_vision_failure(cross_fault, traffic_fault, reason):
 from std_msgs.msg import String
 message=String(data=json.dumps(dict(error=str(reason))))
 # Both topics are intentional: each controller gate ignores faults outside its
 # own phase, including a crosswalk-to-traffic transition between status frames.
 for publisher in (cross_fault,traffic_fault):
  if publisher is not None:publisher.publish(message)

def main():
 p=argparse.ArgumentParser();p.add_argument('--package',type=Path,required=True)
 p.add_argument('--vehicle-config',type=Path,default=Path.home()/'duoia/config/vehicle.json')
 p.add_argument('--model',type=Path);p.add_argument('--validate-only',action='store_true')
 p.add_argument('--crosswalk',action='store_true');p.add_argument('--crosswalk-model',type=Path,default=Path.home()/'duoia/light_preview/models/v2-20261018/crosswalk-640-v2-ep-int8.q.onnx')
 p.add_argument('--crosswalk-fraction',type=float,default=2/3);p.add_argument('--crosswalk-confidence',type=float,default=.4);p.add_argument('--traffic-light',action='store_true');p.add_argument('--light-confidence',type=float,default=.4)
 p.add_argument('--no-finish-wall-brake',action='store_true')
 p.add_argument('--fixed-stops',type=Path)
 a=p.parse_args();grid,path,manifest=load(a.package);validate_manifest(path,manifest,grid.cfg)
 fixed_config=None
 if a.fixed_stops:
  if a.crosswalk or a.traffic_light:raise ValueError('Use fixed stops OR visual stops')
  from fixed_route_stops import load_vehicle_settings as load_settings
 if a.traffic_light and not a.crosswalk:raise ValueError('Traffic-light gating requires crosswalk gate')
 if not 0<a.light_confidence<=1:raise ValueError('Invalid traffic confidence')
 if len(manifest['tasks'])!=2:raise ValueError('This race requires exactly two explicit cone tasks')
 lock=open('/tmp/duoia-mission.lock','a');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
 if a.fixed_stops:fixed_config=load_settings(a.fixed_stops,a.package)
 owners=subprocess.run(['fuser','/dev/car'],capture_output=True)
 if owners.returncode!=1 or owners.stderr.strip():raise RuntimeError('Motor serial is occupied or unavailable')
 out=Path.home()/'duoia/runs'/('forward-'+time.strftime('%Y%m%d-%H%M%S')+'-'+str(os.getpid()));out.mkdir(parents=True)
 # map_server元数据派生自路线包，源地图文件不改。
 import shutil,yaml
 mapdir=out/'map';mapdir.mkdir()
 for name in ('map.pgm','map.json','start_pose.json','end_pose.json'):shutil.copyfile(a.package/name,mapdir/name)
 meta=json.loads((mapdir/'map.json').read_text())
 (mapdir/'map.yaml').write_text(yaml.safe_dump(dict(image='map.pgm',resolution=meta['resolution'],origin=meta['origin'],negate=0,occupied_thresh=.65,free_thresh=.196)))
 (out/'source.json').write_text(json.dumps(dict(fixed_stops=fixed_config,finish_wall_brake=not a.no_finish_wall_brake,effective_tuning=TuningRuntime(grid.cfg).status(),release=str(HERE),sensor_evidence=True,package=str(a.package.resolve()),manifest=manifest,validate_only=a.validate_only,crosswalk=a.crosswalk,crosswalk_fraction=a.crosswalk_fraction,crosswalk_confidence=a.crosswalk_confidence,traffic_light=a.traffic_light,light_confidence=a.light_confidence),indent=2))
 children=[];logs=[];stopping=[False];arm=out/'armed'
 def interrupt(*_):stopping[0]=True
 for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP,signal.SIGTSTP):signal.signal(sig,interrupt)
 def spawn(name,args):
  log=(out/(name+'.log')).open('w');logs.append(log)
  proc=subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT,start_new_session=True);children.append((name,proc));return proc
 def stop(proc):
  if proc.poll() is not None:return
  os.killpg(proc.pid,signal.SIGINT)
  try:proc.wait(timeout=5)
  except subprocess.TimeoutExpired:
   os.killpg(proc.pid,signal.SIGTERM)
   try:proc.wait(timeout=3)
   except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
 import rclpy
 from rclpy.signals import SignalHandlerOptions
 from std_msgs.msg import String
 rclpy.init(signal_handler_options=SignalHandlerOptions.NO);node=rclpy.create_node('forward_session');latest=[None];seen=[0.];vision=[None];vision_seen=[0.]
 def status(msg):
  latest[0]=json.loads(msg.data);seen[0]=time.monotonic()
  with (out/'control.jsonl').open('a') as f:f.write(msg.data+'\n')
 node.create_subscription(String,'/forward/control_status',status,1)
 def correction_log(msg):
  with (out/'stop-correction.jsonl').open('a') as f:f.write(msg.data+'\n')
 node.create_subscription(String,'/forward/stop_correction_log',correction_log,10)
 def vision_status(msg):
  value=json.loads(msg.data)
  if 'scene_age' in value:vision[0]=value;vision_seen[0]=time.monotonic()
 node.create_subscription(String,'/forward/vision_status',vision_status,1)
 cross_seen=[None]
 def cross_status(msg):
  value=json.loads(msg.data);cross_seen[0]=value
  with (out/'crosswalk.jsonl').open('a') as f:f.write(msg.data+'\n')
 if a.crosswalk:node.create_subscription(String,'/forward/crosswalk_observations',cross_status,1)
 if a.traffic_light or a.fixed_stops:
  def traffic_status(msg):
   with (out/'traffic_light.jsonl').open('a') as f:f.write(msg.data+'\n')
  node.create_subscription(String,'/forward/traffic_light_observations',traffic_status,1)
 cross_fault=node.create_publisher(String,'/forward/crosswalk_observations',1) if a.crosswalk else None
 traffic_fault=node.create_publisher(String,'/forward/traffic_light_observations',1) if a.traffic_light or a.fixed_stops else None
 controller=None;driver=None;driver_since=None;cross_worker=None;cross_disabled=False;cross_failure=None;correction_notice=None;evidence_failed=False
 try:
  spawn('evidence',['python3',str(HERE/'sensor_evidence.py'),'--out',str(out/'evidence')])
  spawn('localization',['ros2','launch',str(HERE/'known_localization.launch.py'),'map_dir:='+str(mapdir)])
  args=['python3',str(HERE/'ros_control.py'),'--package',str(a.package),'--arm-file',str(arm)]
  if a.crosswalk:
   cross_args=['python3',str(HERE/'ros_crosswalk.py'),'--model',str(a.crosswalk_model),'--config',str(a.vehicle_config),'--confidence',str(a.crosswalk_confidence)]
   if a.traffic_light:cross_args+=['--traffic-light','--light-confidence',str(a.light_confidence)]
   cross_worker=spawn('crosswalk',cross_args)
   args+=['--crosswalk','--crosswalk-fraction',str(a.crosswalk_fraction),'--crosswalk-confidence',str(a.crosswalk_confidence)]
   if a.traffic_light:args+=['--traffic-light','--light-confidence',str(a.light_confidence)]
  if a.fixed_stops:
   cross_worker=spawn('green_only',['python3',str(HERE/'ros_green_only.py'),'--config',str(a.vehicle_config),'--confidence',str(fixed_config['green_confidence'])])
   args+=['--fixed-stops',str(a.fixed_stops)]
  if not a.no_finish_wall_brake:args.append('--finish-wall-brake')
  if not a.validate_only:args.append('--execute')
  controller=spawn('controller',args);ready_since=None;armed=False
  if not a.validate_only:
   # 控制器在arm文件出现前只发空挡；驱动与定位/视觉同时预热。
   driver=spawn('driver',driver_command(HERE,grid.cfg,a.crosswalk or bool(a.fixed_stops) or not a.no_finish_wall_brake));driver_since=time.monotonic()
  print('PREPARING; logs: '+str(out),flush=True)
  while not stopping[0]:
   rclpy.spin_once(node,timeout_sec=.05);now=time.monotonic()
   for name,proc in children:
    if name=='evidence':
     if proc.poll() is not None and not evidence_failed:
      evidence_failed=True;print('Sensor evidence recorder exited; navigation unchanged',flush=True)
     continue
    if name in ('crosswalk','green_only'):
     if proc.poll() is not None and not cross_disabled:cross_failure='crosswalk_worker_exited_'+str(proc.returncode)
     continue
    if proc.poll() is not None:raise RuntimeError(name+' exited; see '+str(out/(name+'.log')))
   # Publish worker failure until the controller acknowledges its latched state.
   if cross_failure and not cross_disabled:
    publish_vision_failure(cross_fault,traffic_fault,cross_failure)
   subscribers=node.count_subscribers('/forward/pwm') if driver is not None else 0
   if driver is not None and subscribers>1:raise RuntimeError('Expected one exclusive driver')
   if driver_since is not None and now-driver_since>10 and subscribers!=1:raise RuntimeError('Driver subscription unavailable')
   row=latest[0]
   corrected=(row or {}).get('stop_correction') or {}
   notice=(corrected.get('sequence'),corrected.get('state'))
   if corrected.get('state') in ('DONE','FAILED') and notice!=correction_notice:
    correction_notice=notice
    label='TRAFFIC' if corrected.get('context')=='traffic_light' else 'ZEBRA'
    if corrected['state']=='DONE':
     action='LOCAL ROUTE RESUME READY; no pose reset' if (corrected.get('correction') or {}).get('method')=='local_route_resume_no_reset' else 'POSE CORRECTED after excessive deviation'
     print(label+' '+action+'; waiting for '+('green' if label=='TRAFFIC' else 'crosswalk wait'),flush=True)
    else:print(label+' POSE CORRECTION FAILED: '+str(corrected.get('failure'))+'; still stopped; see stop-correction.jsonl',flush=True)
   if a.fixed_stops and row and (row.get('fixed_stops') or {}).get('phase')=='PASSED' and not cross_disabled:
    cross_disabled=True
    if cross_worker and cross_worker.poll() is None:stop(cross_worker)
    print('GREEN PASSED; fixed stops completed',flush=True)
   if a.traffic_light and row and (row.get('traffic_light') or {}).get('state') in ('DISABLED','FAULT_HOLD','PASSED') and not cross_disabled:
    cross_disabled=True
    print('TRAFFIC '+row['traffic_light']['state']+'; stopping vision worker without retry',flush=True)
    (out/('traffic-completed.json' if row['traffic_light']['state']=='PASSED' else 'traffic-disabled.json')).write_text(json.dumps(row['traffic_light'],indent=2))
    if cross_worker and cross_worker.poll() is None:stop(cross_worker)
   if a.crosswalk and row and (row.get('crosswalk_vision') or {}).get('state')=='DISABLED' and not cross_disabled:
    cross_disabled=True
    print('CROSSWALK DISABLED for this run; continuing route; no retry: '+str(row['crosswalk_vision']['failure']),flush=True)
    (out/'crosswalk-disabled.json').write_text(json.dumps(row['crosswalk_vision'],indent=2))
    if cross_worker:stop(cross_worker)
   if row and now-seen[0]<.5 and row['reason']=='ready':
    pose=row['pose'];distance=math.dist(pose[:2],path[0,:2]);angle=abs(math.atan2(math.sin(pose[2]-path[0,2]),math.cos(pose[2]-path[0,2])))
    # 当前路线尚未做任意起点接入；不能把大偏移伪装成已对齐。
    visual=vision[0]
    visual_ready=True # 显式关闭斑马线时仅等待定位
    if a.crosswalk:
     visual_ready=(row.get('crosswalk_vision') or {}).get('state') in ('ACTIVE','DISABLED')
    aligned=distance<.15 and angle<.15 and visual_ready
    if aligned and ready_since is None:ready_since=now
    if not aligned:ready_since=None
    if ready_since is not None and now-ready_since>1 and not armed:
     if a.validate_only:print('VALIDATED localization ready; no motor',flush=True);break
     if subscribers==1:
      arm.touch();armed=True;print('DRIVING; Ctrl+C stops',flush=True)
   else:ready_since=None
   if row and row['reason'] in ('finished','tasks_incomplete'):
    print('FINISHED' if row['reason']=='finished' else 'TASKS INCOMPLETE; endpoint reached without both verified cone passes',flush=True);break
 finally:
  arm.unlink(missing_ok=True)
  if controller:stop(controller)
  if driver:stop(driver)
  for _,proc in reversed(children):stop(proc)
  node.destroy_node();rclpy.try_shutdown()
  for log in logs:log.close()
  lock.close()
if __name__=='__main__':main()
