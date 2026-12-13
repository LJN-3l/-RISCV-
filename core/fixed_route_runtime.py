"""固定路线寻迹：无相机、无YOLO、无在线规划池；持续接收定位闭环。"""
import math
import numpy as np
from core import Tracker
from mapped_route_policy import POLICY,validate_manifest

class Runtime:
    def __init__(self,grid,path,tasks):
        validate_manifest(path,dict(navigation_policy=POLICY,controller='predictive_pp_speed_pi',tasks=tasks),grid.cfg)
        self.grid=grid;self.tracker=Tracker(path,grid.cfg,method='predictive_pp')
        self.tasks={t['id']:t for t in tasks};self.completed=set();self.crossings={}
        self.state_callback=None;self.events=[]
    def prepare(self,timeout=30):return dict(mode=POLICY,online_planner=False,detector_enabled=False)
    def bind_task_state(self,callback):self.state_callback=callback;callback(self.task_state())
    @property
    def mission_finished(self):return self.tracker.done and len(self.completed)==2
    def task_state(self):
        return dict(completed=list(k for k in self.tasks if k in self.completed),remaining=[k for k in self.tasks if k not in self.completed],detector_enabled=False,mission_finished=self.mission_finished,endpoint_reached=self.tracker.done,outcome='completed' if self.mission_finished else ('tasks_incomplete' if self.tracker.done else 'running'),navigation_policy=POLICY)
    def update_completion(self,pose,now):
        # 用真实定位穿越桶横截面计数；不凭索引或规划结果宣布完成。
        for key,t in self.tasks.items():
            if key in self.completed:continue
            d=np.asarray(pose[:2])-t['nominal_xy'];axis=np.array([math.cos(t['yaw']),math.sin(t['yaw'])])
            along=float(d@axis);lat=float(d@np.array([-axis[1],axis[0]])*t['side'])
            state=self.crossings.setdefault(key,dict(previous=along,lateral=lat,crossed=False))
            if along<0:state['crossed']=False
            if state['previous']<0<=along:
                u=-state['previous']/(along-state['previous']);cross_lat=state['lateral']+u*(lat-state['lateral'])
                # 任务计数采用半格以内定位容差；不改变规划/车身碰撞判定。
                tolerance=min(.025,self.grid.res/2)
                clearance=self.grid.cfg.half_width+self.grid.cfg.cone_radius
                state['crossed']=cross_lat>=clearance-tolerance and math.cos(pose[2]-t['yaw'])>.5
                self.events.append(dict(time=now,event='crossing_check',task=key,lateral_m=cross_lat,nominal_clearance_m=clearance,counting_tolerance_m=tolerance,accepted=state['crossed']))
            state.update(previous=along,lateral=lat)
            if state['crossed'] and along>self.grid.cfg.rear_extent+self.grid.cfg.cone_radius:
                self.completed.add(key);self.events.append(dict(time=now,event='mapped_cone_passed',task=key))
                if self.state_callback:self.state_callback(self.task_state())
            else:break
    def tick(self,pose,speed,now,dt):
        self.update_completion(pose,now)
        target,angle=self.tracker.step(pose,speed,dt)
        if self.tracker.done:target=0.
        return target,angle
    def observe(self,*_):return False
    def observe_lidar(self,*_):return None
    def close(self):pass
