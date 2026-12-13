"""离线/ROS适配器共用车端核心。控制tick不等待局部候选计算；不访问电机串口。"""
import os
# 必须在numpy导入前限制数学库线程，避免一个规划进程内部再开满八核。
os.environ.update(OPENBLAS_NUM_THREADS="1",OMP_NUM_THREADS="1",MKL_NUM_THREADS="1")
import math,time
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
import multiprocessing as mp
import numpy as np
from geometry import Map
from core import Tracker,choose_bypass,arc_lengths,passage_index,passage_center

@dataclass(frozen=True)
class Observation:
 task_id: str
 capture_time: float
 xy: tuple
 confidence: float
 color: str
 range_confirmed: bool

class Confirmations:
 """连续三帧中的两帧一致才触发，低阈值不能单帧直接控制车。"""
 def __init__(self):self.history={}
 def accept(self,o,now):
  if not 0<=now-o.capture_time<=.65 or o.confidence<.35 or o.color not in ('red','blue') or not o.range_confirmed or not np.isfinite(o.xy).all():return None
  h=self.history.setdefault(o.task_id,deque(maxlen=3))
  if h and o.capture_time<=h[-1].capture_time:return None
  h.append(o);valid=[x for x in h if 0<=o.capture_time-x.capture_time<=.65 and math.dist(x.xy,o.xy)<.18]
  return tuple(np.mean([x.xy for x in valid],axis=0)) if len(valid)>=2 else None

def worker_setup():
 # 只降低本工作进程优先级，不硬绑核，不影响ROS、控制或相机。
 if hasattr(os,"nice"):os.nice(5)

def warm(folder,cfg):
 grid=Map(folder,cfg)
 return dict(map_shape=grid.shape,pid=os.getpid())

def work(folder,cfg,path,index,xy,side,yaw,cones):
 grid=Map(folder,cfg,cones)
 return choose_bypass(grid,path,index,xy,side,pass_yaw=yaw)

class Runtime:
 def __init__(self,grid,path,tasks):
  self.grid=grid;self.tracker=Tracker(path,grid.cfg);self.tasks={t['id']:t for t in tasks};self.confirm=Confirmations()
  self.pool=ProcessPoolExecutor(1,mp_context=mp.get_context('spawn'),initializer=worker_setup);self.pending=None;self.version=0;self.known={};self.events=[];self.accepted={};self.last_request=-math.inf;self.completed=set();self.crossings={};self.state_callback=None
 def task_state(self):
  return dict(completed=sorted(self.completed),remaining=[k for k in self.tasks if k not in self.completed],detector_enabled=len(self.completed)<len(self.tasks))
 def bind_task_state(self,callback):
  self.state_callback=callback;callback(self.task_state())
 def update_completion(self,pose,now):
  # 实际穿过桶所在横截面且车尾清空才完成；规划成功、识别消失均不计数。
  for key,t in self.tasks.items():
   if key in self.completed or key not in self.known:continue
   xy,_=self.known[key];c,s=math.cos(t['yaw']),math.sin(t['yaw'])
   delta=np.asarray(pose[:2])-xy;along=delta@[c,s];lateral=delta@[-s,c]*t['side']
   heading=abs(math.atan2(math.sin(pose[2]-t['yaw']),math.cos(pose[2]-t['yaw'])))
   state=self.crossings.setdefault(key,dict(armed=False,crossed=False,previous=along))
   if along<0:state['armed']=True
   clearance=self.grid.cfg.half_width+self.grid.cfg.cone_radius
   if state['armed'] and state['previous']<0<=along:
    state['crossed']=lateral>=clearance and heading<math.pi/3
   state['previous']=along
   if along<0:state['crossed']=False
   if state['crossed'] and lateral<clearance:state['crossed']=False
   if state['crossed'] and along>self.grid.cfg.rear_extent+self.grid.cfg.cone_radius and heading<math.pi/3:
    self.completed.add(key);self.confirm.history.pop(key,None)
    self.events.append(dict(time=now,event='cone_completed',task=key))
    if self.state_callback:self.state_callback(self.task_state())
 def prepare(self,timeout=30):
  """仅在发车前调用，地图与进程预热不挤占行驶时间。"""
  return self.pool.submit(warm,str(self.grid.directory),self.grid.cfg).result(timeout=timeout)
 def observe(self,o,now):
  if o.task_id not in self.tasks or o.task_id in self.completed:return False
  xy=self.confirm.accept(o,now)
  if xy is None:return False
  self.known[o.task_id]=(xy,o.capture_time)
  if self.pending is not None:return False
  old=self.accepted.get(o.task_id)
  if old is not None and math.dist(old,xy)<.15:return False
  t=self.tasks[o.task_id];s=self.tracker.s
  ci=passage_index(self.tracker.path,self.tracker.index,xy,t['yaw'])
  center=passage_center(self.grid,xy,t['yaw'],t['side'])
  if ci is None:return False
  if center is not None and np.linalg.norm(self.tracker.path[ci,:2]-center['pose'][:2])<.12:
   self.accepted[o.task_id]=xy;return False
  if now-self.last_request<1/self.grid.cfg.local_hz:return False
  # 从前方入口连接，留给后台计算的路程；过了入口的结果丢弃，不倒退追点。
  entry=int(np.searchsorted(s,s[self.tracker.index]+.45))
  if entry>=len(s)-2:return False
  cones=[v[0] for k,v in self.known.items() if k not in self.completed and now-v[1]<2.]
  f=self.pool.submit(work,str(self.grid.directory),self.grid.cfg,self.tracker.path.copy(),entry,xy,t['side'],t['yaw'],cones)
  self.pending=(f,self.version,entry,o.task_id,xy,now);self.last_request=now;return True
 def tick(self,pose,speed,now,dt):
  self.update_completion(pose,now)
  if self.pending is not None:
   f,version,entry,task,xy,started=self.pending
   if f.done():
    self.pending=None
    try:
     path,info=f.result();latest=self.known.get(task)
     fresh=task not in self.completed and latest is not None and now-latest[1]<.65 and math.dist(latest[0],xy)<.15
     if path is not None and fresh and version==self.version and self.tracker.index<entry:
      self.tracker.replace(path,pose);self.version+=1;self.accepted[task]=xy;state='route_updated'
     else:state='candidate_unavailable_or_obsolete'
     self.events.append(dict(time=now,event=state,elapsed=now-started,detail=info))
    except Exception as exc:self.events.append(dict(time=now,event='candidate_error',error=str(exc)))
  return self.tracker.step(pose,speed,dt)
 def close(self):self.pool.shutdown(wait=True,cancel_futures=True)
