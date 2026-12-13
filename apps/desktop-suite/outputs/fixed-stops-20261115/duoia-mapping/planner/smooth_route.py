"""Offline C2 joins: match position, tangent and curvature, then check the full car."""
import math
import numpy as np
from scipy.interpolate import BPoly
from core import arc_lengths
from mapped_s_planner import crossing_proof, cone_body_gap
from route_package import validate


def smooth(path, grid, targets):
    cfg=grid.cfg;path=np.array(path,copy=True);s=arc_lengths(path)
    # Segment joins can overwrite a short arc's stored k with zero. Derive it
    # from actual geometry so even a one-sample arc receives a smooth join.
    dyaw=np.diff(np.unwrap(path[:,2]));ds=np.diff(s)
    if np.any(ds<1e-8):raise ValueError('路线存在重合采样点')
    segment_k=2*np.sin(dyaw/2)/ds
    path[:,4]=np.r_[segment_k,segment_k[-1]]
    jumps=np.flatnonzero(abs(np.diff(path[:,4]))>1e-6)
    if not len(jumps):return path,dict(applied=False,reason='already_continuous')
    for width in (.5,.4,.6,.8):
        intervals=[]
        for jump in jumps:
            j=jump+1
            lo=max(1,int(np.searchsorted(s,s[j]-width)))
            hi=min(len(path)-2,int(np.searchsorted(s,s[j]+width)))
            # Preserve the established final straight; blend before its entry.
            if jump==jumps[-1] and np.all(abs(path[j:,4])<1e-6):hi=j
            if intervals and lo<=intervals[-1][1]:intervals[-1][1]=hi
            else:intervals.append([lo,hi])
        parts=[];last=0
        for lo,hi in intervals:
            derivatives=[]
            for row in path[[lo,hi]]:
                tangent=np.array([math.cos(row[2]),math.sin(row[2])])
                derivatives.append([row[:2],tangent,row[4]*np.array([-tangent[1],tangent[0]])])
            curve=BPoly.from_derivatives(s[[lo,hi]],derivatives)
            u=np.linspace(s[lo],s[hi],math.ceil((s[hi]-s[lo])/min(.01,cfg.path_spacing/2))+1)
            xy=curve(u);v=curve(u,1);a=curve(u,2);speed=np.linalg.norm(v,axis=1)
            if np.min(speed)<.1:break
            k=(v[:,0]*a[:,1]-v[:,1]*a[:,0])/speed**3
            part=np.column_stack([xy,np.arctan2(v[:,1],v[:,0]),np.ones(len(u)),k])
            parts.extend([path[last:lo],part[:-1]]);last=hi
        else:
            trial=np.vstack(parts+[path[last:]])
            ds=np.diff(arc_lengths(trial))
            numeric_k=np.diff(np.unwrap(trial[:,2]))/ds
            if np.max(abs(numeric_k-(trial[:-1,4]+trial[1:,4])/2))>.002:continue
            rate=float(np.max(abs(np.diff(trial[:,4]))/ds))
            if rate>3.:continue
            try:validate(trial,grid)
            except ValueError:continue
            if not crossing_proof(trial,targets,cfg)[0]:continue
            extras=[cfg.first_cone_extra_clearance,cfg.second_cone_extra_clearance]
            if any(extra>0 and cone_body_gap(trial,t['xy'],cfg)<max(.10,cfg.cone_clearance)+extra-1e-6
                   for t,extra in zip(targets,extras)):continue
            return trial,dict(applied=True,method='quintic_C2',joins=len(jumps),blend_half_length_m=width,
                max_curvature_per_m=float(np.max(abs(trial[:,4]))),max_curvature_rate_per_m2=rate,
                before_max_curvature_step=float(np.max(abs(np.diff(path[:,4])))),
                after_max_curvature_step=float(np.max(abs(np.diff(trial[:,4])))))
    raise ValueError('曲率渐变路线未通过转弯半径/整车碰撞/绕桶净距检查；拒绝上传突变圆弧路线')
