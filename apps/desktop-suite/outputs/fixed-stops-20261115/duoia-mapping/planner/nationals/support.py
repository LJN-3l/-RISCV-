"""Measured wall registration and self-contained route previews for the GUI."""
from pathlib import Path
import json,math,base64,io,html,importlib.util
import numpy as np
from PIL import Image,ImageDraw,ImageFont
from national_planner import *

def _wall_fit(grid,poses,cones,template):
    start,end=poses;cx=[c['xy'][0] for c in cones]
    def ray(seed,axis,sign):
        steps=np.arange(0,2.,.01);xy=np.tile(seed,(len(steps),1));xy[:,axis]+=sign*steps
        ij=grid.ij(xy);ok=(ij[:,0]>=0)&(ij[:,1]>=0)&(ij[:,0]<grid.shape[1])&(ij[:,1]<grid.shape[0])
        free=np.zeros(len(xy),bool);free[ok]=grid.free[ij[ok,1],ij[ok,0]]
        hits=np.flatnonzero(~free)
        if not len(hits) or not .08<steps[hits[0]]<1.5:return None
        return xy[max(0,hits[0]-1)]
    clouds={}
    for label,axis,sign in [('bottom',1,-1),('top',1,1),('left',0,-1),('right',0,1)]:
        seeds=([[x,start[1] if sign<0 else end[1]] for x in np.linspace(start[0]+.1,end[0]-.2,50)] if axis==1
               else [[cx[0]-.7 if sign<0 else cx[-1]+.7,y] for y in np.linspace(.5,end[1]-.4,35)])
        cloud=np.array([v for seed in seeds if (v:=ray(seed,axis,sign)) is not None])
        if len(cloud)<15:raise ValueError('Insufficient wall observations: '+label)
        independent,dependent=cloud[:,1-axis],cloud[:,axis];keep=np.ones(len(cloud),bool)
        for _ in range(3):
            coef=np.polyfit(independent[keep],dependent[keep],1)
            residual=abs(dependent-np.polyval(coef,independent));keep=residual<.10
        if keep.sum()<.7*len(cloud):raise ValueError('Ambiguous wall fit: '+label)
        clouds[label]=dict(coef=coef.tolist(),points=cloud[keep].tolist(),max_residual=float(max(residual[keep])))
    def corner(horizontal,vertical):
        a,b=clouds[horizontal]['coef'];c,d=clouds[vertical]['coef']
        x=(c*b+d)/(1-c*a);return [x,a*x+b]
    observed=np.array([corner('bottom','left'),corner('bottom','right'),corner('top','left'),corner('top','right')])
    L,W=template['geometry']['length_m'],template['geometry']['width_m'];nominal=np.array([[0,0],[L,0],[0,W],[L,W]])
    coefficients=np.linalg.lstsq(np.c_[nominal,np.ones(4)],observed,rcond=None)[0]
    A=coefficients[:2].T;b=coefficients[2]
    scales=np.linalg.svd(A,compute_uv=False)
    if np.linalg.det(A)<=0 or min(scales)<.75 or max(scales)>1.25:
        raise ValueError('实测墙体与模板尺寸相差超过25%，请检查场地尺寸')
    residual=np.linalg.norm(nominal@A.T+b-observed,axis=1)
    if max(residual)>.12:raise ValueError('Outer walls do not support affine template')
    return dict(matrix=A.tolist(),translation=b.tolist(),method='measured_outer_wall_rays_robust_fit',
                walls=clouds,corners=observed.tolist(),max_corner_residual_m=float(max(residual)),
                accepted=True,occupancy_modified=False,stop_landmarks_measured=False)


def registration(grid,poses,cones,template):
    origin=poses[0][:2];yaw=poses[0][2]
    R=np.array([[math.cos(yaw),-math.sin(yaw)],[math.sin(yaw),math.cos(yaw)]])
    class LocalGrid:
        free=grid.free;shape=grid.shape
        def ij(self,points):return grid.ij(np.asarray(points)@R.T+origin)
    localposes=[np.r_[(p[:2]-origin)@R,p[2]-yaw] for p in poses]
    localcones=[dict(c,xy=((np.asarray(c['xy'])-origin)@R).tolist()) for c in cones]
    result=_wall_fit(LocalGrid(),localposes,localcones,template)
    result['matrix']=(R@np.array(result['matrix'])).tolist()
    result['translation']=(R@np.array(result['translation'])+origin).tolist()
    result['corners']=(np.array(result['corners'])@R.T+origin).tolist()
    result['walls_frame']='start_corridor_local'
    return result


def pre_light_exit(source, cfg, template, pdf_standard, straight_m):
    from finish_straight import fit_corridor, straight_tail
    from standard_track import light_target_x
    grid,poses,cones,*_ = read_inputs(source,cfg)
    reg = (dict(matrix=np.eye(2),translation=np.zeros(2)) if pdf_standard
           else registration(grid,poses,cones,template))
    matrix=np.asarray(reg['matrix'])
    metric=np.linalg.norm(matrix[:,0])
    x=light_target_x(template,metric,cfg)-template['stops']['light_brake_lead_m']/metric
    point=matrix[:,0]*x+reg['translation']
    normal=np.linalg.solve(matrix.T,[1.,0.])
    normal/=np.linalg.norm(normal)
    end=poses[1]
    direction,fit=fit_corridor(grid,end,np.linalg.norm(end[:2]-point))
    if direction is None:raise ValueError('省赛末段通道拟合失败：'+fit['reason'])
    axis=np.array([math.cos(end[2]),math.sin(end[2])])
    if np.linalg.norm(direction-axis)*fit['supported_length_m']<=grid.res:
        direction=axis
    if direction@normal<.8:raise ValueError('出口朝向与制动线不一致')
    after=(end[:2]-point)@normal/(direction@normal)
    if after<=0:raise ValueError('灯前制动线位于终点之后')
    # Reserve room for the quintic bend-to-line blend. Audit the finished path.
    length=after+straight_m+.40
    if length>math.hypot(*grid.shape)*grid.res:raise ValueError('灯前直线超过地图可用长度')
    tail=straight_tail(end,direction,length,cfg.path_spacing)
    if abs(wrap(tail[-1,2]-end[2]))>1e-8:
        # Preserve the recorded endpoint yaw on surveyed maps, downstream of the brake.
        i=len(tail)-1-math.ceil(min(1.,after*.5)/cfg.path_spacing)
        span=np.linalg.norm(end[:2]-tail[i,:2])
        curve=BPoly.from_derivatives([0.,span],[[tail[i,:2],direction,[0.,0.]],[end[:2],axis,[0.,0.]]])
        u=np.linspace(0.,span,len(tail)-i)
        v=curve(u,1);a=curve(u,2)
        tail[i:,:2]=curve(u);tail[i:,2]=np.arctan2(v[:,1],v[:,0])
        tail[i:,4]=(v[:,0]*a[:,1]-v[:,1]*a[:,0])/np.linalg.norm(v,axis=1)**3
    return tail,point,normal


def finish_package(folder,route,info,report,template,current_config,token,pdf_standard=False):
    folder=Path(folder);cfg=Config(**report['config'])
    grid,poses,cones,tasks,_,_=read_inputs(folder,cfg)
    reg=(dict(matrix=[[1.,0.],[0.,1.]],translation=[0.,0.],method='pdf_ideal_dimensions',
              accepted=True,stop_landmarks_measured=False) if pdf_standard else registration(grid,poses,cones,template))
    spec=importlib.util.spec_from_file_location('national_stops',Path(__file__).resolve().parent.parent/'standard_track.py')
    standard=importlib.util.module_from_spec(spec);spec.loader.exec_module(standard)
    settings,events=standard.route_stops(route,template,reg,cfg,folder/'route.npy')
    requested=template['planner'].get('pre_light_straight_m',0.)
    if requested and straight_before(route,settings['light_trigger_m'])+1e-6<requested:
        raise ValueError('按实际停车配置复核，灯前直线不足')
    reg['events']=events
    for name,data in [('fixed_stops.json',settings),('standard-template.json',template),
                      ('standard-registration.json',reg),('source-map-token.json',token)]:write_json(folder/name,data)
    m=json.loads((folder/'manifest.json').read_text())
    if m.get('synthetic') and not pdf_standard:raise ValueError('Synthetic maps cannot become vehicle packages')
    if pdf_standard:
        m.update(route_source='pdf_ideal_user_selected',real_map_validated=False,
                 ideal_start_pose=[.4,.45,0.],ideal_end_pose=[7.6,3.55,0.])
        for task in tasks:task['map_source']='pdf_ideal_generated_grid'
        write_json(folder/'pdf-standard.json',dict(field_m=[8,4],lane_m=.9,divider_m=3.2,
                   cones_xy=[[2,1.8],[4,2],[6,2.2]],cone_base_m=[.28,.28],
                   measured_obstacles_used=False,endpoint_source='ideal_zone_centres'))
    # Preserve controller values as fallback defaults; only geometry and safety
    # fields are supplied by the planner. Upload never writes tuning/request.json.
    config=dict(current_config)
    for key in ('wheelbase','front_extent','rear_extent','half_width','requested_radius','steering_limit',
                'path_spacing','cone_radius','cone_margin','wall_margin'):
        config[key]=getattr(cfg,key)
    m.update(config=config,navigation_policy=POLICY,controller='predictive_pp_speed_pi',tasks=tasks,
             mission_policy='two_outer_cones_ordered_all_three_obstacles_validated',
             online_replanning=False,map_contains_cones=True,fixed_stops_required=True,
             green_vision_required=True,field_verified=False,deployment_ready=True,
             national_planner=True)
    m['assets']['fixed_stops.json']=digest(folder/'fixed_stops.json')
    validate_manifest(route,m,cfg);write_json(folder/'manifest.json',m)
    return reg


def preview(folder,route,info,cones):
    folder=Path(folder);grid=Map(folder,default_config());image=Image.open(folder/'map.pgm').convert('RGB')
    xy=np.vstack([route[:,:2],[c['xy'] for c in cones]])
    ij=((xy-grid.origin)@grid.rotation)/grid.res
    padding=.8/grid.res
    x0=max(0,int(ij[:,0].min()-padding));x1=min(image.width,int(ij[:,0].max()+padding)+1)
    y0=max(0,int(image.height-ij[:,1].max()-padding));y1=min(image.height,int(image.height-ij[:,1].min()+padding)+1)
    crop=image.crop((x0,y0,x1,y1));scale=min(6.,1200/crop.width)
    crop=crop.resize((round(crop.width*scale),round(crop.height*scale)),Image.Resampling.NEAREST)
    draw=ImageDraw.Draw(crop);color='#db3535' if info['side']=='above' else '#1673c9'
    def pixel(points):
        q=((np.asarray(points)-grid.origin)@grid.rotation)/grid.res
        return np.column_stack([(q[:,0]-x0)*scale,(image.height-q[:,1]-y0)*scale])
    pixels=pixel(route[:,:2]);draw.line([tuple(p) for p in pixels],fill=color,width=4)
    arc=arc_lengths(route)
    for s in np.linspace(1,arc[-1]-1,6):
        i=min(len(route)-1,int(np.searchsorted(arc,s)));a=route[i,2]-grid.angle
        t=np.array([math.cos(a),-math.sin(a)]);n=np.array([-t[1],t[0]]);p=pixels[i]
        draw.polygon([tuple(p+10*t),tuple(p-7*t+5*n),tuple(p-7*t-5*n)],fill=color)
    for p,c in [(pixels[0],'#008948'),(pixels[-1],'#a62121')]:draw.ellipse((*tuple(p-6),*tuple(p+6)),fill=c)
    crop.save(folder/'route-preview.png')
    encoded=base64.b64encode((folder/'route-preview.png').read_bytes()).decode()
    side=('PDF标准 · ' if info.get('mode')=='pdf' else '实测 · ')+('中桶上绕' if info['side']=='above' else '中桶下绕')
    note=('PDF理想场地：8×4米，通道0.9米；起点(0.40,0.45)，终点(7.60,3.55)，朝向均为0。未按实测桶位调整，也未验证现场碰撞。' if info.get('mode')=='pdf' else '固定停车点由实测墙体和已保存模板生成。')
    page=f'<!doctype html><meta charset="utf-8"><title>{side}</title><style>body{{font:18px system-ui;max-width:1200px;margin:24px auto}}img{{width:100%}}</style><h1>{side}</h1><p>路线 {info["length_m"]:.2f} 米 · 中桶车身净距 {info["cone_body_gaps_m"]["middle"]*100:.1f} 厘米 · 绿点起点，红点终点</p><img src="data:image/png;base64,{encoded}" alt="实测地图路线"><p>{note} 上传不改变行驶调参，不自动发车。</p>'
    (folder/'standard-match.html').write_text(page,encoding='utf-8')
