"""Offline terminal corridor refit. Preserve the endpoint and the two-cone prefix."""
import math
import numpy as np
from core import _connector, arc_lengths
from geometry import wrap
from wall_geometry import wall_distances, boundary_cost
from route_package import validate


def terminal_straight_length(path):
    ds=np.linalg.norm(np.diff(path[:,:2],axis=0),axis=1)
    straight=(np.abs(path[1:,4])<1e-6)&(np.abs(np.diff(np.unwrap(path[:,2])))<1e-6)
    last=np.flatnonzero(~straight)
    return float(ds[(last[-1]+1 if len(last) else 0):].sum())


def fit_corridor(grid,end,requested):
    """Fit cross-section centres through the fixed stop point, in a local frame."""
    axis=np.array([math.cos(end[2]),math.sin(end[2])]);normal=np.array([-axis[1],axis[0]])
    samples=[]
    # Stop at a junction, obstruction, or missing wall; never extrapolate across it.
    extent=min(requested,math.hypot(*grid.shape)*grid.res)
    for distance in np.arange(.1,extent+.001,.1):
        probe=np.r_[end[:2]-distance*axis,end[2]]
        left,right=wall_distances(grid,probe)
        if not .45<left+right<1.4 or not grid.pose_clear(probe):break
        samples.append((-float(distance),(left-right)/2))
    if len(samples)<6:return None,dict(reason='insufficient_terminal_corridor')
    x,y=np.asarray(samples).T
    slope=float(x@y/(x@x))
    for _ in range(6):
        residual=y-slope*x
        weight=np.minimum(1.,.04/np.maximum(abs(residual),1e-9))
        slope=float((weight*x)@y/((weight*x)@x))
    residual=y-slope*x
    info=dict(fit_samples=len(x),fit_rmse_m=float(np.sqrt(np.mean(residual**2))),
              heading_adjustment_deg=math.degrees(math.atan(slope)),supported_length_m=float(-x[-1]))
    if abs(math.atan(slope))>.15 or np.percentile(abs(residual),90)>.10:
        return None,dict(info,reason='corridor_not_straight')
    direction=axis+slope*normal;direction/=np.linalg.norm(direction)
    return direction,info


def straight_tail(end, direction, length, spacing):
    distances=np.linspace(length,0,math.ceil(length/spacing)+1)
    return np.column_stack([end[:2]-distances[:,None]*direction,
                            np.full(len(distances),math.atan2(direction[1],direction[0])),
                            np.ones(len(distances)),np.zeros(len(distances))])


def refit_terminal(path,grid,end,targets,requested=1.5):
    """Try tangent Dubins entry + a zero-curvature tail; retain original on failure."""
    from mapped_s_planner import crossing_proof, cone_body_gap
    path=np.asarray(path);end=np.asarray(end,float);cfg=grid.cfg
    before=terminal_straight_length(path)
    info=dict(applied=False,requested_m=float(requested),before_straight_m=before,after_straight_m=before)
    if not math.isfinite(requested) or requested<0:raise ValueError('Invalid finish straight length')
    if requested==0:return path,dict(info,reason='disabled')
    direction,fit=fit_corridor(grid,end,requested);info.update(fit)
    if direction is None:return path,info
    yaw=math.atan2(direction[1],direction[0])
    maximum=min(requested,fit['supported_length_m'])
    if maximum<=before+.05:return path,dict(info,reason='already_straight')
    ok,proof=crossing_proof(path,targets,cfg)
    if not ok:return path,dict(info,reason='input_task_proof_failed')
    # Keep the entire second crossing until the rear has passed the cone.
    t=targets[-1];axis=np.array([math.cos(t['yaw']),math.sin(t['yaw'])])
    along=(path[:,:2]-t['xy'])@axis
    cleared=np.flatnonzero((np.arange(len(path))>proof[-1]['index']) & (along>cfg.rear_extent+cfg.cone_radius))
    if not len(cleared):return path,dict(info,reason='second_cone_not_cleared')
    s=arc_lengths(path)
    lower=max(int(cleared[0]),int(np.searchsorted(s,s[-1]-maximum-3.)))
    stride=max(1,round(.20/cfg.path_spacing))
    indices=list(range(lower,len(path)-1,stride))
    candidates=0
    # Prefer the longest feasible straight tail, then choose a short, well-cleared join.
    lengths=np.unique(np.r_[maximum,np.arange(.6,maximum,.2)])[::-1]
    for length in lengths:
        if length<.6-1e-8 or length<=before+.05:continue
        tail=straight_tail(end,direction,length,cfg.path_spacing)
        if not grid.clear(tail):continue
        best=None
        for index in indices:
            # Entry must lie ahead; do not create a loop to reach the straight.
            if s[-1]-s[index]<length+.1:continue
            old_length=float(s[-1]-s[index])
            budget=min(old_length*1.20-length,math.dist(path[index,:2],tail[0,:2])*2+1)
            if budget<=0:continue
            connector=_connector(grid,path[index,:3],tail[0,:3],budget)
            candidates+=1
            if connector is None:continue
            if math.dist(connector[-1,:2],tail[0,:2])>1e-5 or abs(wrap(connector[-1,2]-yaw))>1e-5:continue
            suffix=np.vstack([connector[:-1],tail])
            trial=np.vstack([path[:index],suffix])
            if not crossing_proof(trial,targets,cfg)[0]:continue
            extras=[cfg.first_cone_extra_clearance,cfg.second_cone_extra_clearance]
            if any(extra>0 and cone_body_gap(suffix,t['xy'],cfg)<max(.10,cfg.cone_clearance)+extra-1e-6 for t,extra in zip(targets,extras)):continue
            try:validate(trial,grid)
            except ValueError:continue
            suffix_length=float(arc_lengths(suffix)[-1])
            score=float(s[index])+suffix_length+6*suffix_length*boundary_cost(grid,suffix,.22)
            if best is None or score<best[0]:best=(score,trial,index,len(connector)-1)
        if best is not None:
            _,trial,index,join_count=best
            return trial,dict(info,applied=True,reason='fitted_terminal_straight',candidates=candidates,
                after_straight_m=terminal_straight_length(trial),splice_index=index,
                straight_start_index=index+join_count,entry_pose=tail[0,:3].tolist(),
                endpoint_shift_m=float(np.linalg.norm(trial[-1,:2]-path[-1,:2])),
                before_length_m=float(s[-1]),after_length_m=float(arc_lengths(trial)[-1]))
    return path,dict(info,reason='no_clear_tangent_connection',candidates=candidates)


def light_reference(path,template,registration,cfg):
    """Nominal REST position, not the earlier brake-trigger distance."""
    from standard_track import transform, light_target_x
    g=template['geometry'];stops=template['stops']
    metric=float(np.linalg.norm(np.asarray(registration['matrix'])[:,0]))
    x=light_target_x(template,metric,cfg)
    q=transform(path[:,:2],registration,True)
    ids=np.flatnonzero((q[:-1,0]<x)&(q[1:,0]>=x)&(q[:-1,1]>g['width_m']-g['lane_m']-.2))
    if len(ids)!=1:raise ValueError('灯前预期停车点未唯一穿过末段通道，不能确定灯后直线起点')
    i=int(ids[0]);u=float((x-q[i,0])/(q[i+1,0]-q[i,0]))
    arc=arc_lengths(path)
    return float(arc[i]+u*(arc[i+1]-arc[i])),x


def refit_after_light(path,grid,end,targets,template,registration,advance=.5):
    """Mandatory straight tail by nominal light stop + advance metres of route arc.

    The pre-stop tangent connection is replanned; there is no late final rejoin.
    Does not lock steering or change feedback. Actual brake travel is not known
    to the offline planner, so the anchor is explicitly reported as nominal.
    """
    from mapped_s_planner import crossing_proof, cone_body_gap
    if isinstance(advance,bool) or not math.isfinite(advance) or advance<0:
        raise ValueError('灯后转直距离必须为有限非负数')
    inset=template['planner'].get('finish_inward_offset_m',0.)
    if isinstance(inset,bool) or not isinstance(inset,(int,float)) or not math.isfinite(inset) or inset<0:
        raise ValueError('末段向内平移距离必须为有限非负数')
    path=np.asarray(path);end=np.asarray(end,float).copy();cfg=grid.cfg
    base_end=end.copy()
    old_arc=arc_lengths(path);stop_arc,stop_x=light_reference(path,template,registration,cfg)
    if old_arc[-1]-stop_arc<=advance+.3:
        raise ValueError('灯后转直点过于接近终点，无法形成完整直线段')
    direction,fit=fit_corridor(grid,end,float(old_arc[-1]-stop_arc+1.))
    if direction is None:raise ValueError('灯后强制直线拟合失败：'+fit['reason'])
    # Fit the unshifted corridor first, then translate the complete line. Refitting
    # through the shifted endpoint would taper the requested offset into a tilt.
    inward=np.array([direction[1],-direction[0]])
    end[:2]+=inset*inward
    from standard_track import transform
    end_q=transform(end[:2],registration,True)
    local_direction=np.linalg.solve(np.asarray(registration['matrix']),direction)
    if local_direction[0]<=0:raise ValueError('终点直线方向与灯后前进方向冲突')
    stop_to_end=float((end_q[0]-stop_x)/local_direction[0])
    yaw=math.atan2(direction[1],direction[0])
    ok,proof=crossing_proof(path,targets,cfg)
    if not ok:raise ValueError('灯后直线处理前的绕桶次序校验失败')
    target=targets[-1];axis=np.array([math.cos(target['yaw']),math.sin(target['yaw'])])
    cleared=np.flatnonzero((np.arange(len(path))>proof[-1]['index'])&
                          ((path[:,:2]-target['xy'])@axis>cfg.rear_extent+cfg.cone_radius))
    if not len(cleared):raise ValueError('第二桶尚未通过，不能开始末段直线处理')
    lower=max(int(cleared[0]),int(np.searchsorted(old_arc,stop_arc-3.)))
    upper=min(len(path)-2,int(np.searchsorted(old_arc,stop_arc)))
    stride=max(1,round(.15/cfg.path_spacing));indices=list(range(lower,upper+1,stride))
    candidates=0;best=None
    # Small reductions compensate for arc length in the tangent join. No candidate
    # may remain curved beyond the requested post-stop distance.
    for offset in np.unique(np.maximum(0.,advance-np.array([0.,.02,.05,.10])))[::-1]:
        length=stop_to_end-float(offset)
        if length<=.3:continue
        tail=straight_tail(end,direction,length,cfg.path_spacing)
        if not grid.clear(tail):continue
        for index in indices:
            budget=min((old_arc[-1]-old_arc[index])*1.2-length,
                       math.dist(path[index,:2],tail[0,:2])*2+1)
            if budget<=0:continue
            candidates+=1;connector=_connector(grid,path[index,:3],tail[0,:3],budget)
            if connector is None:continue
            if math.dist(connector[-1,:2],tail[0,:2])>1e-5 or abs(wrap(connector[-1,2]-yaw))>1e-5:continue
            suffix=np.vstack([connector[:-1],tail]);trial=np.vstack([path[:index],suffix])
            if not crossing_proof(trial,targets,cfg)[0]:continue
            if any(extra>0 and cone_body_gap(suffix,t['xy'],cfg)<max(.10,cfg.cone_clearance)+extra-1e-6
                   for t,extra in zip(targets,[cfg.first_cone_extra_clearance,cfg.second_cone_extra_clearance])):continue
            try:
                validate(trial,grid)
                new_stop,_=light_reference(trial,template,registration,cfg)
            except ValueError:continue
            start_index=index+len(connector)-1;new_arc=arc_lengths(trial)
            after_stop=float(new_arc[start_index]-new_stop)
            if not -1e-8<=after_stop<=advance+1e-6:continue
            # First honour the requested split, then the existing clearance/length preference.
            score=(abs(advance-after_stop),float(new_arc[-1])+6*float(arc_lengths(suffix)[-1])*boundary_cost(grid,suffix,.22))
            if best is None or score<best[0]:best=(score,trial,index,start_index,new_stop,after_stop,tail[0,:3],length)
        if best is not None:break
    if best is None:
        raise ValueError('无法在灯前预期停车点后 %.2f 米内接入无碰撞直线；未回退为旧末段弯线，请检查地图/停车位置/转弯空间'%advance)
    _,trial,index,start_index,new_stop,after_stop,entry,length=best
    return trial,dict(fit,applied=True,mode='after_light_nominal_stop',reason='light_exit_straight',
        requested_after_light_m=float(advance),actual_after_light_m=after_stop,
        anchor='planned_light_stop_not_brake_trigger_or_measured_stop',light_target_template_x_m=stop_x,
        inward_offset_m=float(inset),inward_direction_map=inward.tolist(),unshifted_end_pose=base_end.tolist(),
        offset_endpoint_shift_m=float(np.linalg.norm(end[:2]-base_end[:2])),
        light_stop_route_s_m=new_stop,straight_start_route_s_m=float(arc_lengths(trial)[start_index]),
        straight_start_index=start_index,splice_index=index,entry_pose=entry.tolist(),
        before_straight_m=terminal_straight_length(path),after_straight_m=terminal_straight_length(trial),
        endpoint_shift_m=float(np.linalg.norm(trial[-1,:2]-path[-1,:2])),
        before_length_m=float(old_arc[-1]),after_length_m=float(arc_lengths(trial)[-1]),candidates=candidates)
