"""Canonical PDF geometry -> measured map registration -> route events.

Only semantic template points are transformed. The occupancy grid and actual
cone detections are never warped or replaced by nominal obstacles.
"""
import hashlib,json,math,os
from pathlib import Path
from dataclasses import replace
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import cKDTree
from scipy.ndimage import distance_transform_edt

DEFAULT=Path(os.environ.get('DUOIA_MAPPING_DATA',str(Path(__file__).resolve().parent.parent)))/'standard_track.json'

def read_template(filename=DEFAULT):
    d=json.loads(Path(filename).read_text(encoding='utf-8-sig'))
    if d['schema']!=1:raise ValueError('Unsupported standard track schema')
    for group in ('geometry','stops','planner','brake','matching'):
        for k,v in d[group].items():
            if isinstance(v,bool) or not isinstance(v,(float,int)) or not math.isfinite(v) or v<0:
                raise ValueError(group+'.'+k+' must be a finite nonnegative number')
    g=d['geometry'];s=d['stops']
    if not 0<g['lane_m']<g['width_m']/2 or not 0<g['divider_m']<g['length_m']/2:raise ValueError('Invalid lane/divider geometry')
    if not 0<g['zone_m']<g['divider_m'] or not 0<g['cone_from_end_m']<g['length_m']/2:raise ValueError('Invalid zone/cone geometry')
    if not g['zone_m']<s['zebra_x_m']<g['divider_m']:raise ValueError('Zebra must be on start corridor')
    if s['zebra_wait_s']<3 or not 0<s['green_confidence']<=1:raise ValueError('Invalid wait/confidence')
    if d['planner'].get('finish_after_light_enabled',0) not in (0,1):raise ValueError('灯后强制直线开关只能为0或1')
    for key in ('first_turn_radius_m','middle_turn_radius_m','last_turn_radius_m'):
        radius=d['planner'].get(key,0.)
        if 0<radius<d['planner']['minimum_radius_m']:raise ValueError('各桶圆弧半径须为 0（自动）或达到最小转弯半径')
    return d

def geometry(t):
    g=t['geometry'];L,W,l,b=g['length_m'],g['width_m'],g['lane_m'],g['divider_m'];c=g['cone_from_end_m']
    walls=np.array([[[0,0],[L,0]],[[L,0],[L,W]],[[L,W],[0,W]],[[0,W],[0,0]],[[0,l],[b,l]],[[L-b,W-l],[L,W-l]]],float)
    cones=np.array([[L-c,W/2],[c,W/2]],float)
    return walls,cones

def transform(x,registration,inverse=False):
    A=np.asarray(registration['matrix']);b=np.asarray(registration['translation'])
    return (np.asarray(x)-b)@np.linalg.inv(A).T if inverse else np.asarray(x)@A.T+b

def matrix(p):
    a,sx,sy,h=p[:4];c,s=math.cos(a),math.sin(a)
    return np.array([[c,-s],[s,c]])@np.array([[sx,h],[0,sy]])

def closest_segments(points,segments):
    a=segments[:,0];v=segments[:,1]-a
    u=np.clip(np.einsum('nki,ki->nk',points[:,None,:]-a,v)/np.sum(v*v,axis=1),0,1)
    q=a+u[:,:,None]*v
    delta=points[:,None,:]-q;idx=np.argmin(np.sum(delta*delta,axis=2),axis=1)
    return delta[np.arange(len(points)),idx]

def register(grid,start,targets,t):
    walls,nominal=geometry(t)
    # Match the INNER surface: thick occupied areas outside the field must not
    # inflate the estimated field size. Gray halos remain collision obstacles.
    band=distance_transform_edt(~grid.free)*grid.res<=max(grid.res*1.5,.06)
    rows,cols=np.where((grid.pixels<90)&band)
    points=(np.column_stack([cols+.5,rows+.5])*grid.res)@grid.rotation.T+grid.origin
    for target in targets:points=points[np.linalg.norm(points-target['xy'],axis=1)>.6]
    if len(points)<100:raise ValueError('Too few observed wall cells for standard-map matching')
    # Use occupied walls, not the free-space/unknown bounding box.
    angle=float(start[2]);R=matrix([angle,1,1,0]);local=points@R
    low=np.percentile(local,1,axis=0);high=np.percentile(local,99,axis=0)
    dims=np.array([t['geometry']['length_m'],t['geometry']['width_m']]);scale=np.clip((high-low)/dims,.76,1.24)
    initial=np.r_[angle,scale,0,low@R.T]
    sample=np.vstack([np.linspace(a,b,max(3,int(np.linalg.norm(b-a)/.1))) for a,b in walls])
    tree=cKDTree(points)
    observed=np.array([v['xy'] for v in targets])
    def residual(p):
        A=matrix(p);b=p[4:];segments=walls@A.T+b
        forward=np.linalg.norm(closest_segments(points,segments),axis=1)
        model=sample@A.T+b;_,idx=tree.query(model)
        backward=np.linalg.norm(model-points[idx],axis=1)
        # Cone residuals are weak anchors, not permission to synthesize cones.
        cones=np.linalg.norm(nominal@A.T+b-observed,axis=1)*.4
        return np.r_[forward,backward,cones]
    lower=np.r_[angle-.45,.75,.75,-.3,initial[4:]-1.5]
    upper=np.r_[angle+.45,1.25,1.25,.3,initial[4:]+1.5]
    fit=least_squares(residual,initial,bounds=(lower,upper),loss='soft_l1',f_scale=.08,max_nfev=160)
    A=matrix(fit.x);b=fit.x[4:];segments=walls@A.T+b
    errors=np.linalg.norm(closest_segments(points,segments),axis=1)
    model_error=tree.query(sample@A.T+b)[0]
    cones=nominal@A.T+b;cone_error=np.linalg.norm(cones-observed,axis=1)
    report=dict(method='robust_affine_wall_registration',matrix=A.tolist(),translation=b.tolist(),
        rotation_rad=float(fit.x[0]),axis_scales=fit.x[1:3].tolist(),shear=float(fit.x[3]),
        wall_median_m=float(np.median(errors)),wall_p90_m=float(np.percentile(errors,90)),
        template_wall_coverage=float(np.mean(model_error<.25)),cone_adjustments_m=cone_error.tolist(),
        actual_wall_points=len(points),occupancy_modified=False,template_source='PDF explicit dimensions, not JPEG pixel scale')
    limits=t['matching']
    ok=fit.success and report['wall_p90_m']<=limits['max_p90_m'] and report['template_wall_coverage']>=limits['minimum_wall_coverage'] and max(cone_error)<=limits['max_cone_shift_m']
    report['accepted']=bool(ok)
    if not ok:raise ValueError('Standard-map match needs review: '+json.dumps(report))
    return report

def planner_config(cfg,t):
    p=t['planner']
    return replace(cfg,requested_radius=p['minimum_radius_m'],first_cone_extra_clearance=p['first_cone_extra_clearance_m'],
        second_cone_extra_clearance=p['second_cone_extra_clearance_m'],first_cone_path_offset=p['first_cone_path_offset_m'])

def validate_finish_gap(gap,zone,front,rear):
    low=front+.05;high=zone-rear-.05
    if not math.isfinite(gap) or gap<low-1e-9 or gap>high+1e-9:
        raise ValueError(f'终点中心距墙需在 {low:.3f}–{high:.3f} 米内（含边界），当前 {gap:.3f} 米；须留足车身和5厘米余量')

def finish_pose(grid,t,registration):
    # Template finish point, recentered in this map's actual final corridor.
    from wall_geometry import wall_distances
    g=t['geometry'];gap=t['stops']['finish_wall_center_gap_m']
    validate_finish_gap(gap,g['zone_m'],grid.cfg.front_extent,grid.cfg.rear_extent)
    p=transform([g['length_m']-gap,g['width_m']-g['lane_m']/2],registration)
    axis=np.asarray(registration['matrix'])[:,0];axis/=np.linalg.norm(axis);yaw=math.atan2(axis[1],axis[0]);normal=np.array([-axis[1],axis[0]])
    left,right=wall_distances(grid,[*p,yaw])
    if not .45<left+right<1.4:raise ValueError('Matched finish corridor is missing or too wide')
    p=p+normal*(left-right)/2
    # Measured front wall sets the final gap in METRES, not scaled template units.
    front,_=wall_distances(grid,[*p,yaw-math.pi/2]);p=p+axis*(front-gap)
    if not grid.pose_clear([*p,yaw]):raise ValueError('Matched finish body intersects map')
    return [*p.tolist(),yaw],dict(front_wall_center_gap_m=gap,measured_lane_m=left+right)

def light_target_x(t,metric,cfg):
    return t['geometry']['length_m']-t['geometry']['divider_m']-(cfg.front_extent+t['stops']['light_front_gap_m'])/metric

def route_stops(path,t,registration,cfg,route_file):
    g=t['geometry'];s=t['stops'];q=transform(path[:,:2],registration,True)
    arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(path[:,:2],axis=0),axis=1))]
    A=np.asarray(registration['matrix']);metric=np.linalg.norm(A[:,0])
    # Gaps/leads remain actual metres. Only landmark locations follow registration.
    zebra_target=s['zebra_x_m']-(cfg.front_extent+s['zebra_front_gap_m'])/metric
    light_target=light_target_x(t,metric,cfg)
    xs=[zebra_target-s['zebra_brake_lead_m']/metric,light_target-s['light_brake_lead_m']/metric]
    def crossing(x,kind):
        mask=(q[:-1,0]<x)&(q[1:,0]>=x)
        region=(q[:-1,1]<g['lane_m']+.2) if kind=='zebra' else (q[:-1,1]>g['width_m']-g['lane_m']-.2)
        ids=np.flatnonzero(mask&region)
        if len(ids)!=1:raise ValueError(kind+' trigger must cross its corridor once; check template/start')
        i=int(ids[0]);u=float((x-q[i,0])/(q[i+1,0]-q[i,0]));pos=path[i,:2]+u*(path[i+1,:2]-path[i,:2])
        return float(arc[i]+u*(arc[i+1]-arc[i])),pos.tolist()
    z,zxy=crossing(xs[0],'zebra');l,lxy=crossing(xs[1],'light')
    if not .1<z<l<arc[-1]-.5:raise ValueError('Fixed stops not ordered on route')
    settings=dict(schema=1,route_sha256=hashlib.sha256(Path(route_file).read_bytes()).hexdigest(),zebra_trigger_m=z,
        zebra_wait_s=s['zebra_wait_s'],light_trigger_m=l,green_confidence=s['green_confidence'],**t['brake'])
    events=dict(zebra=dict(template_x_m=xs[0],map_xy=zxy,route_s_m=z,target_template_x_m=zebra_target),
        light=dict(template_x_m=xs[1],map_xy=lxy,route_s_m=l,target_template_x_m=light_target),
        physical_stop_distance_verified=False,brake_leads_are_tunable_assumptions=True)
    return settings,events

def write_outputs(out,t,registration,path,cfg,endpoint):
    settings,events=route_stops(path,t,registration,cfg,out/'route.npy')
    registration=dict(registration,events=events,finish=endpoint)
    for name,data in [('standard-template.json',t),('standard-registration.json',registration),('fixed_stops.json',settings)]:
        (out/name).write_text(json.dumps(data,ensure_ascii=False,indent=2),encoding='utf-8')
    return registration
