"""PC正式入口：带桶建图 -> 提取两桶 -> 整段交替绕行 -> 可校验路线包。"""
import os
os.environ.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
import argparse,json,tempfile
from pathlib import Path
import numpy as np
from config import CFG
from mapped_cones import scan
from mapped_s_planner import plan
from mapped_route_policy import POLICY,validate_manifest
from route_package import export,load
from standard_track import read_template,register,planner_config,finish_pose,write_outputs,DEFAULT
import math,dataclasses

def radius_config(value):
    """手动指定转弯半径；不得小于舵机几何下限（车端校验用同一公式）。"""
    floor=CFG.wheelbase/math.tan(CFG.steering_limit)
    if value is None:return CFG
    if not math.isfinite(value) or value<=0:raise ValueError('转弯半径必须为正数')
    if value<floor-1e-9:raise ValueError('转弯半径 %.3f m 小于舵机几何下限 %.3f m；车端会拒绝该路线'%(value,floor))
    print('TURN RADIUS: %.3f m (默认 %.3f m, 下限 %.3f m)'%(value,CFG.minimum_radius,floor),flush=True)
    return dataclasses.replace(CFG,requested_radius=float(value))

def main():
    p=argparse.ArgumentParser();p.add_argument('--map',required=True,type=Path);p.add_argument('--out',required=True,type=Path)
    p.add_argument('--radius',type=float,help='最小转弯半径（米），不填用内置值')
    p.add_argument('--template',type=Path,default=DEFAULT)
    p.add_argument('--no-preview',action='store_true');a=p.parse_args()
    try:
        template=read_template(a.template)
        cfg=planner_config(radius_config(a.radius),template)
        if a.radius is not None:
            cfg=dataclasses.replace(cfg,requested_radius=a.radius)
            template['planner']['minimum_radius_m']=a.radius
    except ValueError as exc:
        print('INVALID RADIUS:',exc,flush=True);raise SystemExit(2)
    try:
        grid,poses,targets,inspection=scan(a.map)
        (a.map/'mapped-cones.json').write_text(json.dumps(inspection,indent=2),encoding='utf-8')
        if len(targets)!=2:raise ValueError('带桶模式需恰好两个可分离的紧凑地图障碍；当前检出 '+str(len(inspection['candidates']))+' 个，不能用比例点位替代')
        if not inspection['start_clear'] or not inspection['end_clear']:raise ValueError('记录起点或终点的车身与原始地图冲突')
        registration=register(grid,poses[0],targets,template)
        recorded_end=list(poses[1])
        poses[1],finish_info=finish_pose(grid,template,registration)
        print('STANDARD MATCH:',json.dumps(registration),flush=True)
        print('MAPPED CONES:',json.dumps(targets),flush=True)
        # Leave curvature headroom for tangent/curvature-continuous joins.
        search_cfg=dataclasses.replace(cfg,requested_radius=cfg.minimum_radius*1.12)
        path,report=plan(a.map,search_cfg,*poses,targets,start_corridor_m=template['planner'].get('start_corridor_m',0.))
        from finish_straight import refit_terminal,refit_after_light
        from geometry import Map
        terminal_grid=Map(a.map,search_cfg,[t['xy'] for t in targets])
        if template['planner'].get('finish_after_light_enabled',0):
            path,terminal=refit_after_light(path,terminal_grid,poses[1],targets,template,registration,
                                           template['planner'].get('finish_after_light_m',.5))
        else:
            path,terminal=refit_terminal(path,terminal_grid,poses[1],targets,
                                        template['planner'].get('finish_straight_m',0.))
        from smooth_route import smooth
        from core import arc_lengths
        from finish_straight import terminal_straight_length,light_reference
        old_path=path
        path,report['smoothing']=smooth(path,Map(a.map,cfg,[t['xy'] for t in targets]),targets)
        for key in ('splice_index','straight_start_index'):
            if key in terminal:terminal[key]=int(np.argmin(np.linalg.norm(path[:,:2]-old_path[terminal[key],:2],axis=1)))
        terminal['after_straight_m']=terminal_straight_length(path)
        terminal['after_length_m']=float(arc_lengths(path)[-1])
        if terminal.get('mode')=='after_light_nominal_stop':
            terminal['light_stop_route_s_m']=light_reference(path,template,registration,cfg)[0]
            terminal['straight_start_route_s_m']=float(arc_lengths(path)[terminal['straight_start_index']])
            terminal['actual_after_light_m']=terminal['straight_start_route_s_m']-terminal['light_stop_route_s_m']
            if not -1e-8<=terminal['actual_after_light_m']<=terminal['requested_after_light_m']+1e-6:raise ValueError('平滑后灯后直线距离超限')
        if report.get('start_corridor'):
            first=int(np.flatnonzero(abs(path[:,4])>1e-6)[0])-1
            report['start_corridor'].update(distance_m=float(arc_lengths(path)[first]),end_pose=path[first,:3].tolist())
        report['length_m']=float(arc_lengths(path)[-1])
        report['terminal_straight']=terminal
        finish_info['terminal_straight']=terminal
        from mapped_s_planner import cone_body_gap
        report['cone_body_gaps_m']=[cone_body_gap(path,t['xy'],cfg) for t in targets]
        if terminal['applied']:
            poses[1]=path[-1,:3].tolist()
            report['pre_refit_cost']=report.pop('cost',None)
        print('TERMINAL STRAIGHT:',json.dumps(terminal),flush=True)
        tasks=[dict(id=t['id'],nominal_xy=t['xy'],yaw=t['yaw'],side=t['side'],source='occupied_map_component',component=t['component'],association_radius=.5) for t in targets]
        manifest=dict(navigation_policy=POLICY,controller='predictive_pp_speed_pi',tasks=tasks)
        proof=validate_manifest(path,manifest,cfg)
        if np.linalg.norm(path[-1,:2]-poses[1][:2])>1e-6:raise ValueError('完整路线未抵达标准图匹配终点')
        a.out.parent.mkdir(parents=True,exist_ok=True)
        with tempfile.TemporaryDirectory() as d:
            f=Path(d)/'route.npy';np.save(f,path);export(a.map,f,a.out,cfg,tasks)
        mpath=a.out/'manifest.json';m=json.loads(mpath.read_text());m.update(manifest)
        m.update(mission_policy='two_cones_ordered_alternating_sides_required',online_replanning=False,vision_required=False,map_contains_cones=True)
        m.update(standard_template=True,planned_end=poses[1],recorded_end=recorded_end,fixed_stops_required=True,green_vision_required=True)
        mpath.write_text(json.dumps(m,indent=2),encoding='utf-8')
        report.update(minimum_radius_m=cfg.minimum_radius,route_policy=POLICY,proof=proof,visual_class_confirmed=False,map_obstacles_extracted=True,actual_cones_confirmed=False,recorded_start=poses[0],recorded_end=recorded_end,planned_end=poses[1])
        registration=write_outputs(a.out,template,registration,path,cfg,dict(pose=poses[1],**finish_info))
        from standard_view import render as render_standard
        render_standard(a.out,grid,path,template,registration)
        (a.out/'planning-report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
        load(a.out);validate_manifest(path,m,cfg)
        (a.map/'planning-failure.json').unlink(missing_ok=True)
        print('COMPLETE MAPPED S PACKAGE:',a.out,flush=True)
        if not a.no_preview:
            from planning_view import render
            render(a.map,a.out,open_browser=False)
            if os.name=='nt' and not os.environ.get('DUOIA_NO_BROWSER'):
                import webbrowser
                webbrowser.open((a.out/'standard-match.html').resolve().as_uri())
    except (ValueError,RuntimeError) as exc:
        (a.map/'planning-failure.json').write_text(json.dumps(dict(stage='mapped_two_cones_complete_route',error=str(exc),partial_exported=False),ensure_ascii=False,indent=2),encoding='utf-8')
        raise

if __name__=='__main__':main()
