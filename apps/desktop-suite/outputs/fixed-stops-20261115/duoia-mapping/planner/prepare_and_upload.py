"""电脑读取车端最新建图，规划后上传；从不启动电机。"""
import argparse,sys,json,base64,tarfile,io,subprocess,time,getpass,os
from pathlib import Path
ROOT=Path(__file__).resolve().parent;sys.path.insert(0,str(ROOT.parent/'transport'))
from duoia_vehicle_ssh import run
DATA=Path(os.environ.get('DUOIA_MAPPING_DATA',str(ROOT.parent)))/'planner'

def checked_run(source, timeout):
 result=run(source,timeout=timeout)
 if result.returncode:
  detail=result.stderr.decode('utf-8',errors='replace').strip()
  secret=os.environ.get('DUOIA_SSH_PASSWORD')
  if secret:detail=detail.replace(secret,'[redacted]')
  if 'Vehicle serial mismatch' in detail:
   detail='车辆身份不匹配：主力车页面为 8772，备用车页面为 8782；修改 IP 不会切换车型。请打开对应车辆页面。'
  raise RuntimeError('车端操作失败：'+(detail[-1800:] or 'SSH 返回码 '+str(result.returncode)))
 return result

def main():
 p=argparse.ArgumentParser();p.add_argument('--expected-token',type=Path);a=p.parse_args()
 if not os.environ.get("DUOIA_SSH_PASSWORD"):os.environ["DUOIA_SSH_PASSWORD"]=getpass.getpass("SSH password: ")
 remote="""from pathlib import Path
import json,io,tarfile,base64,hashlib
root=Path.home()/'duoia';token=json.loads((root/'maps/latest.json').read_text());folder=Path(token['directory']).resolve()
assert folder.parent==(root/'maps').resolve() and token['state']=='ready'
assert json.loads((folder/'ready.json').read_text())==token
buf=io.BytesIO()
with tarfile.open(fileobj=buf,mode='w:gz') as tar:
 for name in ['map.pgm','map.json','start_pose.json','end_pose.json']:
  if name in token['sha256']:assert hashlib.sha256((folder/name).read_bytes()).hexdigest()==token['sha256'][name]
  tar.add(folder/name,arcname=name)
print(json.dumps(dict(name=folder.name,token=token,archive=base64.b64encode(buf.getvalue()).decode())))
"""
 r=checked_run(remote,timeout=30);data=json.loads(r.stdout.decode());stamp=time.strftime('%Y%m%d-%H%M%S')+'-'+str(os.getpid());
 if a.expected_token and data['token']!=json.loads(a.expected_token.read_text(encoding='utf-8')):raise RuntimeError('Latest map changed before download; retry pipeline')
 folder=DATA/'maps'/('vehicle-'+stamp);folder.mkdir()
 with tarfile.open(fileobj=io.BytesIO(base64.b64decode(data['archive'])),mode='r:gz') as t:t.extractall(folder,filter='data')
 out=DATA/'packages'/('vehicle-'+stamp)
 try:
  extra=['--radius',os.environ['DUOIA_PLAN_RADIUS']] if os.environ.get('DUOIA_PLAN_RADIUS') else []
  subprocess.run([sys.executable,str(ROOT/'prepare_pc.py'),'--map',str(folder),'--out',str(out)]+extra,check=True)
 except subprocess.CalledProcessError:
  failure=folder/'planning-failure.json'
  detail=json.loads(failure.read_text(encoding='utf-8')) if failure.exists() else dict(error='PC planner exited before generating a route')
  detail['source_map_token']=data['token']
  source="from pathlib import Path; p=Path.home()/'duoia/route_packages'; p.mkdir(exist_ok=True); (p/'latest_failure.json').write_text("+repr(json.dumps(detail,ensure_ascii=False))+",encoding='utf-8')"
  checked_run(source,timeout=15)
  print('PLANNING FAILED: stage',detail.get('stage'),'No route uploaded. Details:',failure,flush=True)
  return 1
 (out/'source-map-token.json').write_text(json.dumps(data['token']),encoding='utf-8')
 buf=io.BytesIO()
 with tarfile.open(fileobj=buf,mode='w:gz') as t:
  for f in out.iterdir():
   if f.is_file():t.add(f,arcname=f.name)
 remote="""from pathlib import Path
import io,base64,tarfile,sys,json
root=Path.home()/'duoia';folder=root/'route_packages'/NAME;folder.mkdir(parents=True)
with tarfile.open(fileobj=io.BytesIO(base64.b64decode(DATA)),mode='r:gz') as t:t.extractall(folder,filter='data')
sys.path.insert(0,str(root/'forward_current'))
from route_package import load
from mapped_route_policy import validate_manifest
from fixed_route_runtime import Runtime
grid,path,manifest=load(folder)
validate_manifest(path,manifest,grid.cfg)
from fixed_route_stops import load_settings
load_settings(folder/'fixed_stops.json',folder)
assert json.loads((root/'maps/latest.json').read_text())==json.loads((folder/'source-map-token.json').read_text()),'A newer map was saved; prepare again'
link=root/'route_packages/latest';temp=root/'route_packages/latest.new'
if temp.is_symlink():temp.unlink()
temp.symlink_to(folder,target_is_directory=True);temp.replace(link)
print('READY: bash ~/duoia/start_forward_navigation.sh')
""".replace('NAME',repr(out.name)).replace('DATA',repr(base64.b64encode(buf.getvalue()).decode()))
 r=checked_run(remote,timeout=30);print(r.stdout.decode())
 receipt=DATA/'latest-upload.json';temp=receipt.with_suffix('.tmp-'+str(os.getpid()))
 temp.write_text(json.dumps(dict(package=out.name)),encoding='utf-8');temp.replace(receipt)
if __name__=='__main__':
 try:raise SystemExit(main())
 except Exception as exc:print(str(exc),file=sys.stderr,flush=True);raise SystemExit(1)
