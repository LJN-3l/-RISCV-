"""One fixed zebra stop, one fixed traffic stop, fresh green releases once.

Distances are route arc length from the saved start, not time, straight-line
distance, or the final resting position. No vision-based red/zebra triggers.
"""
from pathlib import Path
from dataclasses import replace
import math,json,hashlib
from crosswalk_gate import CrosswalkGate,Settings

NUMBERS=('zebra_trigger_m','zebra_wait_s','light_trigger_m','green_confidence',
         'brake_pwm','brake_engage_s','brake_neutral_s','brake_reverse_s')
TEST_PRESET_SUPPORTED=True
GREEN_CONFIRM_FRAMES = 4
GREEN_CONFIRM_SECONDS = 0.18
GREEN_MAX_GAP_SECONDS = 0.25

def read_test_presets(filename):
    p=Path(filename)
    if not p.exists():return dict(schema=1,traffic_wait_timeout_enabled=False)
    d=json.loads(p.read_text(encoding='utf-8'))
    if (not isinstance(d,dict) or set(d)!={'schema','traffic_wait_timeout_enabled'} or
        d['schema']!=1 or type(d['traffic_wait_timeout_enabled']) is not bool):
        raise ValueError('Invalid test presets')
    return d

def load_vehicle_settings(filename,package):
    d=load_settings(filename,package)
    d['traffic_wait_timeout_enabled']=read_test_presets(Path.home()/'duoia/tuning/test-presets.json')['traffic_wait_timeout_enabled']
    return d

def load_settings(filename,package):
    d=json.loads(Path(filename).read_text(encoding='utf-8-sig'))
    if set(d)!=set(NUMBERS)|{'schema','route_sha256'} or d['schema']!=1:
        raise ValueError('Invalid fixed_stops.json fields/schema')
    for name in NUMBERS:
        v=d[name]
        if isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v):
            raise ValueError(name+' must be finite')
    if not 0<d['zebra_trigger_m']<d['light_trigger_m']:raise ValueError('Stop order must be zebra then traffic')
    if d['zebra_wait_s']<3:raise ValueError('Zebra wait must be at least 3 seconds after stopping')
    if not 0<d['green_confidence']<=1:raise ValueError('Invalid green confidence')
    if d['brake_pwm']!=1356:raise ValueError('Current verified driver brake PWM is 1356')
    for name in ('brake_engage_s','brake_neutral_s','brake_reverse_s'):
        if not 0<d[name]<=.25:raise ValueError(name+' must be >0 and <=0.25s for current driver')
    route=Path(package)/'route.npy'
    if hashlib.sha256(route.read_bytes()).hexdigest()!=d['route_sha256']:
        raise ValueError('Fixed stops belong to another route. Re-run PC standard-template planning for this map.')
    import numpy as np
    path=np.load(route);total=float(np.linalg.norm(np.diff(path[:,:2],axis=0),axis=1).sum())
    if d['light_trigger_m']>=total-.5:raise ValueError('Traffic stop must be before the finish segment')
    return d


class FixedRouteStops:
    def __init__(self,settings):
        self.cfg=dict(settings);self.phase='DRIVE_ZEBRA';self.brake=None
        self.low_since=None;self.hold_since=None;self.wait_since=None
        self.green_stamp=None;self.last_capture=-math.inf;self.last_green=None
        self.last_sequence=None
        self.reset_green_confirmation()
        self.events=[];self.released=False;self.progress=0.;self.failure=None

    @property
    def blocked(self):return self.phase in ('BRAKE_ZEBRA','HOLD_ZEBRA','BRAKE_LIGHT','WAIT_GREEN')
    @property
    def brake_active(self):return self.brake is not None and not self.brake.brake_finished

    def emit(self,event,now,**details):
        self.events.append(dict(event=event,monotonic_stamp=now,phase=self.phase,**details))

    def start_stop(self,kind,now,speed):
        c=self.cfg;s=replace(Settings(),brake_pwm=c['brake_pwm'],
            brake_engage_seconds=c['brake_engage_s'],brake_neutral_seconds=c['brake_neutral_s'],brake_seconds=c['brake_reverse_s'])
        self.brake=CrosswalkGate(s);self.brake.state='STOPPING'
        self.brake.brake_since=now if speed>s.brake_entry_speed else None
        self.brake.brake_finished=self.brake.brake_since is None
        self.brake.brake_phase='engage';self.brake.brake_phase_since=now
        self.phase='BRAKE_'+kind;self.low_since=None;self.green_stamp=None
        self.emit('fixed_'+kind.lower()+'_brake',now,speed=speed,progress_m=self.progress)

    def reset_green_confirmation(self):
        self.green_count = 0
        self.first_green_stamp = None
        self.green_stamp = None

    def observe_green(self,message,now):
        # Only a frame CAPTURED AFTER entering WAIT_GREEN can release the car.
        # Green seen before stopping (or a queued old frame) never skips stop.
        if self.phase!='WAIT_GREEN':return False
        if not isinstance(message,dict):
            self.reset_green_confirmation()
            return False
        if message.get('error'):
            self.reset_green_confirmation()
            self.failure=str(message['error']);return False
        try:
            stamp=float(message['capture_monotonic']);hits=message['detections'];seq=message['sequence']
            if stamp<=self.last_capture or stamp<self.wait_since:return False
            if (type(seq) is not int or seq<1 or not isinstance(hits,list) or
                not math.isfinite(stamp) or not 0<=now-stamp<=GREEN_MAX_GAP_SECONDS):
                self.reset_green_confirmation()
                return False
            if seq==self.last_sequence:return False
            if (self.last_sequence is None or seq!=self.last_sequence+1 or
                stamp-self.last_capture>GREEN_MAX_GAP_SECONDS):
                self.reset_green_confirmation()
            self.last_sequence=seq;self.last_capture=stamp
            green=any(isinstance(h,dict) and h.get('label')=='green' and
                      math.isfinite(float(h.get('confidence',0))) and
                      float(h.get('confidence',0))>=self.cfg['green_confidence'] for h in hits)
        except (TypeError,KeyError,ValueError,OverflowError):
            self.reset_green_confirmation()
            return False
        if not green:
            self.reset_green_confirmation()
            return False
        if self.green_count==0:self.first_green_stamp=stamp
        self.green_count+=1
        if self.green_count<GREEN_CONFIRM_FRAMES or stamp-self.first_green_stamp<GREEN_CONFIRM_SECONDS:
            return False
        if self.green_stamp is None:
            self.emit('fixed_green_detected',now,capture_monotonic=stamp,frames=self.green_count)
        self.green_stamp=stamp;self.last_green=now;self.failure=None
        return True

    def tick(self,now,speed,progress,*,active=True,feedback_valid=True):
        self.released=False
        if not active or not feedback_valid or not all(math.isfinite(v) for v in (speed,progress)):
            self.low_since=None
            if self.phase=='WAIT_GREEN':self.reset_green_confirmation()
            if self.phase=='HOLD_ZEBRA':self.hold_since=None
            if self.brake_active:self.brake.brake_finished=True
            return self.blocked
        if not self.blocked:self.progress=max(self.progress,progress)
        if self.phase=='DRIVE_ZEBRA' and self.progress>=self.cfg['zebra_trigger_m']:
            self.start_stop('ZEBRA',now,speed)
        elif self.phase=='DRIVE_LIGHT' and self.progress>=self.cfg['light_trigger_m']:
            self.start_stop('LIGHT',now,speed)
        if self.phase in ('BRAKE_ZEBRA','BRAKE_LIGHT'):
            if self.brake_active:self.low_since=None;return True
            if abs(speed)>.06:self.low_since=None;return True
            if self.low_since is None:self.low_since=now
            if now-self.low_since>=.3:
                if self.phase=='BRAKE_ZEBRA':
                    self.phase='HOLD_ZEBRA';self.hold_since=now;self.low_since=None;self.emit('fixed_zebra_hold',now)
                else:
                    self.phase='WAIT_GREEN';self.wait_since=now
                    self.reset_green_confirmation();self.last_sequence=None
                    self.emit('fixed_wait_green',now)
        elif self.phase=='HOLD_ZEBRA':
            # Modest hysteresis prevents TF noise from repeatedly resetting 3s.
            if abs(speed)>.12:
                if self.low_since is None:self.low_since=now
                if now-self.low_since>=.3:self.hold_since=None
            else:
                self.low_since=None
                if self.hold_since is None:self.hold_since=now
            if self.hold_since is not None and now-self.hold_since>=self.cfg['zebra_wait_s'] and abs(speed)<=.12:
                self.phase='DRIVE_LIGHT';self.released=True;self.emit('fixed_zebra_resume',now)
        elif self.phase=='WAIT_GREEN':
            if self.green_stamp is not None and 0<=now-self.green_stamp<=GREEN_MAX_GAP_SECONDS and abs(speed)<=.12:
                self.phase='PASSED';self.released=True;self.emit('fixed_green_resume',now)
            elif (self.cfg.get('traffic_wait_timeout_enabled',False) and self.wait_since is not None
                  and now-self.wait_since>=10. and abs(speed)<=.12):
                self.phase='PASSED';self.released=True
                self.emit('fixed_test_timeout_resume',now,wait_seconds=now-self.wait_since,test_preset=True)
        return self.blocked

    def motor_pwm(self,motor,now,speed,*,active,feedback_valid):
        if not self.blocked:return motor
        return self.brake.motor_pwm(1500,now,speed,active=active,feedback_valid=feedback_valid) if self.brake else 1500

    def status(self,now):
        return dict(phase=self.phase,progress_m=self.progress,settings=self.cfg,
            brake_active=self.brake_active,brake_phase=self.brake.brake_phase if self.brake else None,
            wait_remaining=max(0.,self.cfg['zebra_wait_s']-(now-self.hold_since)) if self.phase=='HOLD_ZEBRA' and self.hold_since is not None else None,
            traffic_test_timeout_enabled=self.cfg.get('traffic_wait_timeout_enabled',False),
            traffic_test_remaining=max(0.,10.-(now-self.wait_since)) if self.phase=='WAIT_GREEN' and self.wait_since is not None and self.cfg.get('traffic_wait_timeout_enabled',False) else None,
            green_capture=self.green_stamp,green_frames=self.green_count,green_required_frames=GREEN_CONFIRM_FRAMES,
            failure=self.failure,policy='fixed_positions_green_only_once')

    def drain_events(self):
        e=self.events+(self.brake.drain_events() if self.brake else []);self.events=[];return e
