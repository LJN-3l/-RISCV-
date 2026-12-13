"""斑马线框位置启停：纯逻辑，无相机、ROS或电机I/O。"""
import math
from collections import deque
from dataclasses import dataclass


@dataclass(frozen=True)
class Settings:
    lower_fraction: float = 2/3   # 框面积进入画面下半部的比例
    bottom_fraction: float = .60 # 同一个框下沿到达原图高度60%才触发
    confidence: float = .20       # 遮光实景低置信度检出；已复核原始负样本
    wait_seconds: float = 3.0     # 停稳后连续等待时间
    stopped_speed: float = .03    # m/s，绝对速度低于此值视作近似静止
    settle_seconds: float = .25   # 持续低速确认，避免单次测速波动
    moving_speed: float = .06     # 停稳后的回差；不把零附近噪声当成重新移动
    moving_seconds: float = .15   # 连续超阈值才重置等待
    moving_distance: float = .025 # 还需同向累计位移，避免速度尖峰反复清零
    brake_pwm: int = 1356         # 与遥控倒车PWM一致
    brake_seconds: float = .50    # 触发后直接请求倒车0.5秒
    brake_entry_speed: float = .03 # 已静止不请求倒车
    max_frame_age: float = 1.0    # 采集到触发的最大帧龄；不是测距
    clear_seconds: float = .8     # 恢复后，连续新画面无斑马线
    rearm_travel: float = 1.0     # 恢复后行进至少1m再重置，防止同一条重复触发


def lower_half_fraction(box, width, height):
    """box为原图xywh；只计算可见框面积，不用网络补边坐标。"""
    if len(box)!=4 or not all(math.isfinite(float(v)) for v in [*box,width,height]):
        raise ValueError('Nonfinite or invalid bbox')
    x,y,w,h=map(float,box)
    if width<=0 or height<=0 or w<=0 or h<=0:raise ValueError('Empty bbox/image')
    x1=max(0.,x);x2=min(float(width),x+w);y1=max(0.,y);y2=min(float(height),y+h)
    if x2<=x1 or y2<=y1:raise ValueError('Box outside image')
    return max(0.,y2-max(y1,height/2))/(y2-y1)


class CrosswalkGate:
    def __init__(self,settings=None):
        self.cfg=settings or Settings();self.state='SEARCH';self.last_capture=-math.inf
        self.frame=None;self.low_since=None;self.hold_since=None;self.clear_since=None
        self.clear_last=None;self.travel=0.;self.completed=0;self.resumed=False
        self.last_event=None;self.moving_since=None;self.moving_displacement=0.
        self.brake_since=None;self.brake_finished=False
        self.brake_phase=None
        self.event_sequence=0;self.events=deque(maxlen=64)

    def emit(self,event,now,speed):
        self.last_event=event;self.event_sequence+=1
        self.events.append(dict(sequence=self.event_sequence,event=event,monotonic_stamp=now,state=self.state,speed=speed))

    def drain_events(self):
        events=list(self.events);self.events.clear();return events

    def disable(self, now, speed):
        if self.state=='DISABLED':return
        if self.brake_since is not None and not self.brake_finished:
            self.brake_finished=True;self.emit('brake_released_vision_disabled',now,speed)
        self.state='DISABLED';self.brake_finished=True;self.resumed=False
        self.low_since=None;self.hold_since=None;self.moving_since=None;self.moving_displacement=0.
        self.emit('vision_disabled_for_run',now,speed)

    def motor_pwm(self,motor,now,speed,active=True,feedback_valid=True):
        """斑马线专用：直接给0.5秒倒车请求，然后回中位。"""
        if self.brake_since is None or self.brake_finished:return motor
        reason=None
        if not active or not feedback_valid or not math.isfinite(speed):reason='feedback_or_disarm'
        elif self.state!='STOPPING':reason='stop_confirmed'
        elif now-self.brake_since>=self.cfg.brake_seconds:reason='reverse_complete'
        if reason:
            self.brake_finished=True;self.emit('brake_released_'+reason,now,speed);return motor
        return self.cfg.brake_pwm

    def observe(self,message,now):
        """仅接受新鲜、递增的采集时间戳；空检测帧也要显式发布。"""
        if self.state=='DISABLED':return False
        try:
            stamp=float(message['capture_monotonic']);width=int(message['width']);height=int(message['height'])
            if not math.isfinite(stamp) or not 0<=now-stamp<=self.cfg.max_frame_age or stamp<=self.last_capture:return False
            if message.get('error') or width<=0 or height<=0:return False
            detections=message['detections']
            if not isinstance(detections,list):return False
            ratios=[];bottoms=[];trigger=False
            for hit in detections:
                conf=float(hit.get('confidence',0.))
                if hit.get('label')!='crosswalk' or not math.isfinite(conf) or conf<self.cfg.confidence:continue
                ratio=lower_half_fraction(hit['box_xywh'],width,height)
                bottom=min(float(height),float(hit['box_xywh'][1])+float(hit['box_xywh'][3]))/height
                ratios.append(ratio);bottoms.append(bottom)
                trigger=trigger or (ratio>=self.cfg.lower_fraction and bottom>=self.cfg.bottom_fraction)
        except (KeyError,ValueError,TypeError,OverflowError):return False
        self.last_capture=stamp;self.frame=dict(stamp=stamp,present=bool(ratios),ratio=max(ratios,default=0.),bottom=max(bottoms,default=0.),trigger=trigger)
        if self.state=='CLEARING':
            if ratios:self.clear_since=None
            elif self.clear_since is None or self.clear_last is None or stamp-self.clear_last>self.cfg.max_frame_age:
                self.clear_since=stamp
            self.clear_last=stamp
        return True

    def tick(self,now,speed,dt,active=True,feedback_valid=True,vision_ready=True):
        self.resumed=False
        if self.state=='DISABLED':return False
        if not feedback_valid or not math.isfinite(speed):
            self.low_since=None;self.hold_since=None;self.moving_since=None;self.moving_displacement=0.
            if self.brake_since is not None:self.brake_finished=True
            if self.state=='HOLD':
                self.state='STOPPING';self.emit('odometry_wait_reset',now,None)
            return self.state in ('STOPPING','HOLD')
        if not active:
            if self.brake_since is not None:self.brake_finished=True
            return False
        fresh=self.frame is not None and 0<=now-self.frame['stamp']<=self.cfg.max_frame_age
        if self.state=='SEARCH' and fresh and self.frame['trigger']:
            self.state='STOPPING';self.low_since=None;self.emit('bbox_trigger',now,speed)
            self.brake_since=now if speed>=self.cfg.brake_entry_speed else None;self.brake_finished=False
            self.brake_phase='reverse' if self.brake_since is not None else None
            if self.brake_since is not None:
                self.emit('brake_started',now,speed);self.emit('reverse_drive_started',now,speed)
        if self.state=='STOPPING':
            # 倒车请求完成后再确认停稳；低速不截断用户要求的0.5秒请求。
            if self.brake_since is not None and not self.brake_finished:
                self.low_since=None;return True
            if abs(speed)<=self.cfg.stopped_speed:
                if self.low_since is None:self.low_since=now
                if now-self.low_since>=self.cfg.settle_seconds:
                    self.state='HOLD';self.hold_since=now;self.moving_since=None;self.moving_displacement=0.;self.emit('stopped_wait_started',now,speed)
            else:self.low_since=None
        elif self.state=='HOLD':
            if abs(speed)>self.cfg.moving_speed:
                if self.moving_since is None or self.moving_displacement*speed<0:
                    self.moving_since=now;self.moving_displacement=0.
                self.moving_displacement+=speed*min(.1,max(0.,dt))
                if now-self.moving_since>=self.cfg.moving_seconds and abs(self.moving_displacement)>=self.cfg.moving_distance:
                    self.state='STOPPING';self.low_since=None;self.hold_since=None;self.moving_since=None;self.moving_displacement=0.;self.emit('motion_wait_reset',now,speed)
            else:self.moving_since=None;self.moving_displacement=0.
            # 超阈值尚待确认时仍保持空挡，不能恰好在计时到期时放行。
            if self.state=='HOLD' and self.moving_since is None and now-self.hold_since>=self.cfg.wait_seconds and vision_ready:
                self.state='CLEARING';self.completed+=1;self.resumed=True;self.travel=0.
                self.clear_since=None;self.clear_last=None;self.emit('resume_tracking',now,speed)
        elif self.state=='CLEARING':
            self.travel+=max(0.,speed)*min(.1,max(0.,dt))
            if fresh and self.clear_since is not None and self.clear_last-self.clear_since>=self.cfg.clear_seconds and self.travel>=self.cfg.rearm_travel:
                self.state='SEARCH';self.emit('rearmed_after_passage',now,speed)
        return self.state in ('STOPPING','HOLD')

    def status(self,now):
        return dict(state=self.state,completed=self.completed,last_event=self.last_event,
                    lower_fraction=None if self.frame is None else self.frame['ratio'],
                    bottom_fraction=None if self.frame is None else self.frame['bottom'],
                    required_bottom_fraction=self.cfg.bottom_fraction,
                    frame_age=None if self.frame is None else now-self.frame['stamp'],
                    wait_remaining=max(0.,self.cfg.wait_seconds-(now-self.hold_since)) if self.state=='HOLD' else None,
                    motion_confirmation_pending=self.moving_since is not None,
                    motion_displacement_m=self.moving_displacement,event_sequence=self.event_sequence,
                    brake_active=self.brake_since is not None and not self.brake_finished and self.state=='STOPPING',
                    brake_phase=self.brake_phase,
                    travel_after_resume=self.travel)

    def control(self,runtime,pwm,target,speed,now,dt,active=True,feedback_valid=True,vision_ready=True):
        """只覆盖纵向目标，保留路线、进度和转向；恢复时重置PI及一次起步状态。"""
        blocked=self.tick(now,speed,dt,active,feedback_valid,vision_ready)
        if blocked:target=0.;runtime.tracker.speed=0.
        if self.resumed:
            from core import ForwardPWM
            pwm=ForwardPWM(runtime.grid.cfg);runtime.tracker.speed=0.;target=0.
        return target,pwm,blocked
