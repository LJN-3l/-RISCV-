"""Only measured log-derived metrics; no invented servo feedback or true pose."""
import json,math,hashlib
from pathlib import Path
import numpy as np
from tuning_schema import extract,digest,LEGACY_OPTIONAL
def read_rows(path):
 rows=[];invalid=0
 if not path.exists():return rows,invalid
 for line in path.read_bytes().splitlines():
  try:
   d=json.loads(line)
   if not isinstance(d,dict):raise ValueError()
   rows.append(d)
  except (ValueError,TypeError):invalid+=1
 return rows,invalid
def stats(values):
 if not values:return None
 a=np.array(values,float)
 return dict(rmse=float(np.sqrt(np.mean(a*a))),mae=float(np.mean(abs(a))),p95=float(np.percentile(abs(a),95)),maximum=float(np.max(abs(a))))
def analyze(folder):
 folder=Path(folder);rows,invalid=read_rows(folder/'control.jsonl');source=json.loads((folder/'source.json').read_text());route=np.load(folder/'route.npy')
 valid=[r for r in rows if isinstance(r.get('monotonic_stamp'),(int,float))]
 if not valid:raise ValueError('无有效控制记录')
 t0=next((r['monotonic_stamp'] for r in valid if r.get('target',0)>0),valid[0]['monotonic_stamp'])
 records=[];params={};events=[];speederrors=[];lateralerrors=[];headingerrors=[];corrections=[]
 fallback=extract(source['manifest']['config'])
 for key in LEGACY_OPTIONAL:
  if key not in source['manifest']['config']:fallback.pop(key,None)
 fallback_hash=digest(fallback)
 for r in valid:
  t=r['monotonic_stamp']-t0
  if t<0:continue
  tuning=r.get('tuning') or {};values=tuning.get('effective_values') or tuning.get('values') or fallback;h=tuning.get('effective_hash') or tuning.get('hash') or fallback_hash
  params[h]=dict(id=tuning.get('version') or '历史路线包',hash=h,values=values)
  p=r.get('pose');v=r.get('speed',0);target=r.get('target',0);tr=r.get('tracking') or {};idx=tr.get('index');lateral=heading=refyaw=None
  if p is not None and len(p)==3 and np.isfinite(p).all() and isinstance(idx,int):
   lo=max(0,idx-40);hi=min(len(route)-1,idx+41)
   if hi>lo:
    aa=route[lo:hi,:2];bb=route[lo+1:hi+1,:2];dd=bb-aa;u=np.clip(np.sum((np.array(p[:2])-aa)*dd,axis=1)/np.maximum(np.sum(dd*dd,axis=1),1e-12),0,1);qq=aa+u[:,None]*dd;k=int(np.argmin(np.linalg.norm(qq-p[:2],axis=1)))
    j=lo+k;dyaw=math.atan2(math.sin(route[j+1,2]-route[j,2]),math.cos(route[j+1,2]-route[j,2]));refyaw=float(route[j,2]+u[k]*dyaw)
    delta=np.array(p[:2])-qq[k];lateral=float(-math.sin(refyaw)*delta[0]+math.cos(refyaw)*delta[1]);heading=math.atan2(math.sin(p[2]-refyaw),math.cos(p[2]-refyaw))
  driving=target>0 and r.get('reason')=='tracking'
  if driving:
   speederrors.append(target-v)
   if lateral is not None:lateralerrors.append(lateral);headingerrors.append(math.degrees(heading))
  record=dict(t=t,target=target,speed=v,speed_source=r.get('speed_source','tf'),speed_tf=r.get('speed_tf',v),pose_tf=r.get('pose_tf',p),scan_feedback=r.get('scan_feedback'),approach_speed_limit=(r.get('crosswalk') or {}).get('approach_speed_limit'),speed_error=target-v,pwm=r.get('motor_pwm'),steering=r.get('steering'),lateral=lateral,heading_error_deg=math.degrees(heading) if heading is not None else None,pose=p,odom_pose=r.get('odom_pose'),reason=r.get('reason'),version=params[h]['id'],parameter_hash=h,index=idx,driving=driving,predicted_cross_track=tr.get('cross_track'),reference_yaw_rate=(float(route[min(idx,len(route)-1),4])*target if isinstance(idx,int) else None),odom_yaw_rate=None)
  record['tracking_input']=tr.get('tracking_input')
  record['regulation']=tr.get('regulation')
  record['gyro']=r.get('gyro') or tr.get('gyro')
  record['speed_control']=r.get('speed_control')
  records.append(record)
  for key in ('crosswalk_events','traffic_events','fixed_stop_events','finish_wall_events'):
   for e in r.get(key,[]):events.append(dict(e,kind=key,t=e.get('monotonic_stamp',r['monotonic_stamp'])-t0))
 for prev,r in zip(records,records[1:]):
  dt=r['t']-prev['t']
  if dt>0 and r['odom_pose'] and prev['odom_pose']:
   dy=r['odom_pose'][2]-prev['odom_pose'][2];r['odom_yaw_rate']=math.atan2(math.sin(dy),math.cos(dy))/dt
 corrections,_=read_rows(folder/'stop-correction.jsonl')
 timing={}
 for e in events:
  timing.setdefault(e['event'],e['t'])
 hold=(timing.get('resume_tracking',0)-timing.get('stopped_wait_started',0)) if 'resume_tracking' in timing and 'stopped_wait_started' in timing else None
 if 'fixed_zebra_resume' in timing and 'fixed_zebra_hold' in timing:hold=timing['fixed_zebra_resume']-timing['fixed_zebra_hold']
 integration=sum((b['t']-a['t'])*(abs(a['speed_error'])+abs(b['speed_error']))/2 for a,b in zip(records,records[1:]) if a['driving'] and b['driving'] and 0<b['t']-a['t']<.5)
 last=valid[-1];annotation=json.loads((folder/'annotation.json').read_text()) if (folder/'annotation.json').exists() else dict(validity='unreviewed',note='未人工确认是否有接触或干预')
 metadata=json.loads((folder/'download.json').read_text()) if (folder/'download.json').exists() else {}
 map_hash=source['manifest']['assets']['map.pgm'];route_hash=source['manifest']['assets']['route.npy']
 return dict(id=folder.name,source=source['package'],map_hash=map_hash,route_hash=route_hash,release=source.get('release'),outcome=last.get('reason'),task_state=last.get('task_state'),duration=max(0,last['monotonic_stamp']-t0),records=records,route=route.tolist(),parameters=list(params.values()),parameter_changes=max(0,len(params)-1),events=events,corrections=corrections,annotation=annotation,invalid_rows=invalid,raw_sha256=hashlib.sha256((folder/'control.jsonl').read_bytes()).hexdigest(),download=metadata,metrics=dict(speed=stats(speederrors),lateral=stats(lateralerrors),heading=stats(headingerrors),speed_iae=integration,crosswalk_hold_s=hold,reset_count=sum('reset' in e['event'] for e in events)),limitations=['轨迹与速度来自控制器选用的TF或雷达扫描反馈，不是真实位置真值；原TF和来源保留在记录中。','里程计角速度由航向差分；若有陀螺仪内环记录，单独保留实测角速度、内环目标和补舵。规划参考=曲率×目标速度，不等同内环目标。','舵机仅记录指令，无实际舵角/力矩反馈。','IAE按相邻有效行驶样本积分，跨停等或>0.5秒缺口不积分。'])
