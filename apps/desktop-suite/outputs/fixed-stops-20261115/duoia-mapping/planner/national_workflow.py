"""GUI subprocess: generate two candidates, or publish one explicitly selected ID."""
from pathlib import Path
import sys,os,json,base64,hashlib,io,tarfile,time,re,argparse,dataclasses
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'transport'))
from duoia_vehicle_ssh import run,check_result
sys.path.insert(0,str(HERE/'nationals'))
sys.path.insert(0,str(HERE.parents[3]/'work/nationals-planning'))
from national_planner import *
from support import finish_package,preview,pre_light_exit

DATA=Path(os.environ.get('DUOIA_MAPPING_DATA',str(HERE.parent)))/'planner'
GEOMETRY_KEYS=('wheelbase','front_extent','rear_extent','half_width','steering_limit')

def remote(source,timeout=45):
    result=run(source,timeout);check_result(result);return json.loads(result.stdout)

SNAPSHOT=r'''
from pathlib import Path
import json,base64,hashlib,sys
from dataclasses import asdict
r=Path.home()/'duoia';token=json.loads((r/'maps/latest.json').read_text());f=Path(token['directory']).resolve()
assert f.parent==(r/'maps').resolve() and token['state']=='ready'
assert json.loads((f/'ready.json').read_text())==token
files={}
for n in ['map.pgm','map.json','start_pose.json','end_pose.json']:
 b=(f/n).read_bytes();h=hashlib.sha256(b).hexdigest()
 if n in token['sha256']:assert h==token['sha256'][n],'Map checksum mismatch'
 files[n]=dict(data=base64.b64encode(b).decode(),sha256=h)
a=(r/'forward_current').resolve();p=(r/'route_packages/latest').resolve();m=json.loads((p/'manifest.json').read_text())
sys.path.insert(0,str(a));from config import Config
from tuning_runtime import TuningRuntime
t=TuningRuntime(Config(**m['config']));assert not t.error,t.error
cfg=asdict(t.cfg)
assert json.loads((r/'maps/latest.json').read_text())==token,'Map changed during download'
print(json.dumps(dict(token=token,files=files,config=cfg,active=str(a))))
'''

def atomic_json(path,value):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    tmp=path.with_name(path.name+'.tmp-'+str(os.getpid()));write_json(tmp,value);tmp.replace(path)

def build_candidates(snapshot,template,data,vehicle,serial):
    data=Path(data);stamp=time.strftime('%Y%m%d-%H%M%S')+'-'+str(time.time_ns()%1000000)
    generation='national-'+stamp;folder=data/'maps'/generation;folder.mkdir(parents=True)
    for name in INPUT_NAMES:
        item=snapshot['files'][name];blob=base64.b64decode(item['data'])
        if hashlib.sha256(blob).hexdigest()!=item['sha256']:raise ValueError('Downloaded map checksum mismatch')
        (folder/name).write_bytes(blob)
    write_json(folder/'source-map-token.json',snapshot['token'])
    p=template['planner'];geometry={k:snapshot['config'][k] for k in GEOMETRY_KEYS}
    cfg=dataclasses.replace(default_config(),**geometry,requested_radius=p['minimum_radius_m'],
                            cone_margin=p.get('cone_clearance_m',.12),wall_margin=p.get('wall_margin_m',.04))
    from simulate import make_map
    ideal=make_map(data/'maps'/(generation+'-pdf'))
    ideal_template=json.loads(json.dumps(template))
    ideal_template['geometry'].update(length_m=8,width_m=4,lane_m=.9,divider_m=3.2,zone_m=.8)
    ideal_template['stops']['zebra_x_m']=2.8
    available={};errors={};candidates=[]
    for mode,source,used_template in [('measured',folder,template),('pdf',ideal,ideal_template)]:
        try:
            straight_m=p.get('pre_light_straight_m',0.)
            tail=pre_light_exit(source,cfg,used_template,mode=='pdf',straight_m) if straight_m else None
            radii=tuple(p.get(k+'_turn_radius_m',0.) for k in ('first','middle','last'))
            results,report=plan(source,cfg,turn_radii=radii,light_exit=tail,straight_m=straight_m)
        except ValueError as exc:
            errors.update({(mode,side):str(exc) for side in ('above','below')});continue
        for route,info in results:
            side=info['side'];identifier=generation+('-pdf' if mode=='pdf' else '')+'-'+side;out=data/'packages'/identifier
            try:
                info=dict(info,mode=mode)
                save_candidate(source,out,cfg,route,info,report)
                finish_package(out,route,info,report,used_template,snapshot['config'],snapshot['token'],pdf_standard=mode=='pdf')
                preview(out,route,info,report['cones'])
                meta=dict(vehicle=vehicle,serial=serial,generation=generation,side=side,mode=mode,
                          token=snapshot['token'],geometry=geometry,active=snapshot['active'],
                          source_checksums={n:snapshot['files'][n]['sha256'] for n in INPUT_NAMES},
                          checksums={f.name:digest(f) for f in out.iterdir() if f.is_file()})
                write_json(out/'selection.json',meta)
                available[mode,side]=dict(id=identifier,side=side,mode=mode,available=True,length_m=info['length_m'],
                      pre_light_straight_m=info.get('pre_light_straight_m'),
                      middle_gap_m=info['cone_body_gaps_m']['middle'],min_cone_gap_m=min(info['cone_body_gaps_m'].values()),
                      preview_url='/planner/packages/'+identifier+'/route-preview.png',
                      detail_url='/planner/packages/'+identifier+'/standard-match.html')
            except ValueError as exc:errors[mode,side]=str(exc)
    if not available:raise ValueError('没有可用路线：'+str(errors))
    for mode in ('measured','pdf'):
        for side in ('above','below'):
            candidates.append(available.get((mode,side),dict(side=side,mode=mode,available=False,
                              reason=errors.get((mode,side),'当前转弯约束下未找到可行路线'))))
    recommended=next(iter(available.values()))
    result=dict(generation=generation,vehicle=vehicle,source_map=Path(snapshot['token']['directory']).name,
                token=snapshot['token'],recommended=recommended['side'],recommended_id=recommended['id'],
                candidates=candidates,uploaded_id=None)
    atomic_json(data/'national-candidates.json',result)
    return result

def selected_candidate(data,identifier,vehicle,serial):
    if not isinstance(identifier,str) or not re.fullmatch(r'national-[0-9-]+-(?:pdf-)?(above|below)',identifier):raise ValueError('无效候选路线编号')
    index=json.loads((data/'national-candidates.json').read_text(encoding='utf-8'))
    if index['vehicle']!=vehicle:raise ValueError('候选路线属于另一辆车')
    if not any(c.get('available') and c.get('id')==identifier for c in index['candidates']):raise ValueError('候选已过期，请重新规划')
    folder=data/'packages'/identifier;meta=json.loads((folder/'selection.json').read_text())
    if meta['vehicle']!=vehicle or meta['serial']!=serial or meta['generation']!=index['generation']:raise ValueError('候选车辆或批次不匹配')
    for name,expected in meta['checksums'].items():
        if Path(name).name!=name or digest(folder/name)!=expected:raise ValueError('候选文件发生变化，请重新规划')
    return folder,meta,index

UPLOAD=r'''
from pathlib import Path
import json,base64,tarfile,io,sys,hashlib,subprocess,fcntl,os,time,shlex
from dataclasses import asdict
d=json.loads(base64.b64decode(PAYLOAD));r=Path.home()/'duoia'
locks=[open(p,'a') for p in ['/tmp/duoia-config.lock','/tmp/duoia-mission.lock',str(r/'tuning/write.lock')]]
for lock in locks:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
assert subprocess.run(['fuser','/dev/car','/dev/laser','/dev/imu'],capture_output=True).returncode==1,'请先结束导航或建图，再上传路线'
assert json.loads((r/'maps/latest.json').read_text())==d['meta']['token'],'车上已有新地图，请重新规划'
source=Path(d['meta']['token']['directory'])
for name in ('map.pgm','map.json','start_pose.json','end_pose.json'):
 assert hashlib.sha256((source/name).read_bytes()).hexdigest()==d['meta'].get('source_checksums',d['meta']['checksums'])[name],'地图或起终点已变化，请重新规划'
a=(r/'forward_current').resolve();assert str(a)==d['meta']['active'],'车端程序版本已变化，请重新规划'
sys.path.insert(0,str(a))
from route_package import load,validate
from tuning_runtime import TuningRuntime
from mapped_route_policy import validate_manifest
from fixed_route_stops import load_settings
from geometry import Map
previous=(r/'route_packages/latest').resolve();old_grid,_,_=load(previous)
effective=asdict(TuningRuntime(old_grid.cfg).cfg)
for k,v in d['meta']['geometry'].items():assert abs(effective[k]-v)<1e-9,'车辆几何参数已变化，请重新规划: '+k
request=r/'tuning/request.json';request_hash=hashlib.sha256(request.read_bytes()).hexdigest()
folder=r/'route_packages'/d['name']
if folder.exists():
 for n,h in d['meta']['checksums'].items():assert hashlib.sha256((folder/n).read_bytes()).hexdigest()==h,'同名车端路线文件不一致'
else:
 folder.mkdir()
 with tarfile.open(fileobj=io.BytesIO(base64.b64decode(d['archive'])),mode='r:gz') as tar:tar.extractall(folder,filter='data')
for n,h in d['meta']['checksums'].items():assert hashlib.sha256((folder/n).read_bytes()).hexdigest()==h
g,path,m=load(folder);validate_manifest(path,m,g.cfg);load_settings(folder/'fixed_stops.json',folder)
t=TuningRuntime(g.cfg);assert not t.error
validate(path,Map(folder,t.cfg,[c['xy'] for c in m['obstacles']]))
if (a/'vehicle_calibration.py').exists():
 from vehicle_calibration import validate_vehicle
 req=json.loads(request.read_text());validate_vehicle(req['vehicle'],req['values'],folder)
backup=r/'backups'/('route-select-'+str(time.time_ns()));backup.mkdir(parents=True)
(backup/'previous-package.txt').write_text(str(previous));(backup/'request.json').write_bytes(request.read_bytes())
link=r/'route_packages/latest';tmp=link.with_name('latest.select-'+str(os.getpid()))
assert not tmp.exists() and not tmp.is_symlink()
try:
 tmp.symlink_to(folder,target_is_directory=True);tmp.replace(link)
 cmd='source "$HOME/duoia/environment.sh"; python3 '+shlex.quote(str(a/'latest_forward.py'))+' --check-only'
 checked=subprocess.run(['bash','-lc',cmd],capture_output=True,text=True,timeout=60)
 assert checked.returncode==0,(checked.stdout+'\n'+checked.stderr)[-2000:]
 assert json.loads((r/'maps/latest.json').read_text())==d['meta']['token'],'上传期间地图变化'
 for name in ('map.pgm','map.json','start_pose.json','end_pose.json'):
  assert hashlib.sha256((source/name).read_bytes()).hexdigest()==d['meta'].get('source_checksums',d['meta']['checksums'])[name],'上传期间起终点或地图变化'
 assert hashlib.sha256(request.read_bytes()).hexdigest()==request_hash,'调参数据发生变化'
except BaseException:
 if tmp.is_symlink():tmp.unlink()
 tmp.symlink_to(previous,target_is_directory=True);tmp.replace(link);raise
print(json.dumps(dict(package=str(folder),side=d['meta']['side'],backup=str(backup),tuning_unchanged=True,
                     request_hash=request_hash,motors_started=False,check=checked.stdout.strip())))
'''

def upload(data,identifier,vehicle,serial):
    folder,meta,index=selected_candidate(data,identifier,vehicle,serial)
    buffer=io.BytesIO()
    with tarfile.open(fileobj=buffer,mode='w:gz') as tar:
        for f in folder.iterdir():
            if f.is_file():tar.add(f,arcname=f.name)
    payload=dict(name=identifier,meta=meta,archive=base64.b64encode(buffer.getvalue()).decode())
    reply=remote(UPLOAD.replace('PAYLOAD',repr(base64.b64encode(json.dumps(payload).encode()).decode())),90)
    atomic_json(data/'latest-upload.json',dict(package=identifier));index['uploaded_id']=identifier
    atomic_json(data/'national-candidates.json',index);write_json(folder/'upload-receipt.json',reply)
    return reply

def main():
    parser=argparse.ArgumentParser();parser.add_argument('action',choices=['plan','upload']);parser.add_argument('--expected-token',type=Path);parser.add_argument('--candidate-id');args=parser.parse_args()
    vehicle=os.environ.get('DUOIA_VEHICLE','main');serial=os.environ.get('DUOIA_EXPECTED_SERIAL')
    if not serial:raise ValueError('Missing selected vehicle identity')
    if args.action=='plan':
        snapshot=remote(SNAPSHOT)
        if args.expected_token and snapshot['token']!=json.loads(args.expected_token.read_text()):raise ValueError('最新地图已变化，请重新确认保存结果')
        template=json.loads((DATA.parent/'standard_track.json').read_text(encoding='utf-8-sig'))
        result=build_candidates(snapshot,template,DATA,vehicle,serial)
        print('实测与PDF标准的上下绕均已检查；可选 '+str(sum(c['available'] for c in result['candidates']))+' 条。请选择路线再上传。',flush=True)
    else:print(json.dumps(upload(DATA,args.candidate_id,vehicle,serial),ensure_ascii=False),flush=True)

if __name__=='__main__':
    try:main()
    except Exception as exc:print(str(exc),file=sys.stderr,flush=True);raise SystemExit(1)
