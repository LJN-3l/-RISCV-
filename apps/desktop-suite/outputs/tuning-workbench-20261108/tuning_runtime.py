"""Non-blocking config-file polling; no motor or ROS publishing interface."""
from pathlib import Path
from dataclasses import replace,asdict
import json,time
from tuning_schema import extract,request_check,digest,effective_values
DEFAULT_PATH=Path.home()/'duoia/tuning/request.json'
class TuningRuntime:
 def __init__(self,cfg,path=DEFAULT_PATH):
  self.path=Path(path);self.cfg=cfg;self.hardware_forward_max=cfg.forward_max;self.version='package-default';self.error=None
  self.pending=None;self.last_poll=-1e10;self.still_since=None;self.applied_at=None;self.revision=None
  self.startup_values=asdict(cfg);self.values=extract(asdict(cfg));self.hash=digest(self.values)
  self.read(initial=True)
 def read(self,initial=False):
  try:
   if not self.path.exists():return
   stat=self.path.stat();revision=(stat.st_mtime_ns,stat.st_size)
   if revision==self.revision:return
   d=json.loads(self.path.read_text());values=request_check(d)
   if values['forward_max']>self.hardware_forward_max:raise ValueError('请求PWM超过本轮启动驱动上限')
   self.revision=revision;self.error=None
   if d['id']==self.version and d['hash']==self.hash:
    self.pending=None;self.still_since=None;return
   self.pending=d
   if initial:self.apply(values,d)
  except Exception as e:self.error=str(e)[:200];self.pending=None;self.still_since=None
 def apply(self,values,d):
  self.cfg=replace(self.cfg,**effective_values(values,self.startup_values));self.values=values;self.version=d['id'];self.hash=d['hash']
  self.applied_at=time.monotonic();self.pending=None;self.still_since=None;self.error=None
 def poll(self,now,*,speed,target,feedback_valid,braking,correction_busy):
  if now-self.last_poll>=1:
   self.last_poll=now;self.read()
  stopped=feedback_valid and abs(speed)<=.03 and target<=0 and not braking and not correction_busy
  if not stopped:self.still_since=None
  elif self.still_since is None:self.still_since=now
  if self.pending and self.pending['mode']=='stationary' and self.still_since is not None and now-self.still_since>=.5:
   self.apply(request_check(self.pending),self.pending);return True
  return False
 def status(self):
  effective=extract(asdict(self.cfg))
  return dict(version=self.version,hash=self.hash,values=self.values,effective_values=effective,effective_hash=digest(effective),applied_at=self.applied_at,pending_version=(self.pending or {}).get('id'),pending_mode=(self.pending or {}).get('mode'),error=self.error)
