"""遥控→确认新图保存→电脑规划上传→读回验证。绝不自动发车。"""
import argparse,getpass,json,os,subprocess,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT.parent/'transport'))
from duoia_vehicle_ssh import run,check_result

def snapshot(include_map=False):
 source="""from pathlib import Path
import json,hashlib
r=Path.home()/'duoia';p=r/'maps/latest.json';t=json.loads(p.read_text()) if p.exists() else None
valid=False
if t and t.get('state')=='ready':
 f=Path(t['directory']).resolve()
 valid=f.parent==(r/'maps').resolve() and (f/'ready.json').is_file() and json.loads((f/'ready.json').read_text())==t
 if valid:
  valid=all((f/n).is_file() and hashlib.sha256((f/n).read_bytes()).hexdigest()==t['sha256'][n] for n in ['map.pgm','map.json','start_pose.json']) and (f/'end_pose.json').is_file()
p=r/'route_packages/latest/source-map-token.json'
route=json.loads(p.read_text()) if p.exists() else None
result=dict(token=t,valid=valid,route=route)
if INCLUDE_MAP and valid:
 import base64
 result['map_pgm']=base64.b64encode((f/'map.pgm').read_bytes()).decode()
print(json.dumps(result))
"""
 source=source.replace('INCLUDE_MAP',repr(include_map))
 r=run(source,timeout=15);check_result(r);return json.loads(r.stdout.decode())

def new_map_ready(before,current):
 return current['valid'] and current['token'] is not None and current['token']!=before

def main():
 p=argparse.ArgumentParser();p.add_argument('--resume',action='store_true',help='仅补做已保存最新地图的规划上传，不启动遥控');a=p.parse_args()
 if not os.environ.get('DUOIA_SSH_PASSWORD'):os.environ['DUOIA_SSH_PASSWORD']=getpass.getpass('SSH password: ')
 before=snapshot();token=before['token']
 if not a.resume:
  mapper=ROOT.parent/'remote/remote_wasd.py'
  print('1/3 Map WITH both cones in their race positions. Esc saves and automatically plans the complete S route.',flush=True)
  try:result=subprocess.run([sys.executable,str(mapper)],cwd=ROOT.parent)
  except KeyboardInterrupt:
   print('Mapping interrupted. Recover with mapping.ps1 -Resume after saving.',flush=True);return 1
  print('Mapping process exited:',result.returncode,'; checking saved map independently.',flush=True)
  deadline=time.monotonic()+45
  while True:
   current=snapshot()
   if new_map_ready(token,current):break
   if time.monotonic()>=deadline:raise RuntimeError('No new complete map found; old map will NOT be prepared. Use -Resume after save completes.')
   time.sleep(2)
 else:
  current=before
  if not current['valid']:raise RuntimeError('Latest map is incomplete; cannot prepare')
 expected=current['token']
 print('2/3 Saved map:',expected['directory'],'; planning and uploading on PC.',flush=True)
 receipt=ROOT/'pipeline_expected_map.json';receipt.write_text(json.dumps(expected),encoding='utf-8')
 result=subprocess.run([sys.executable,str(ROOT/'prepare_and_upload.py'),'--expected-token',str(receipt)])
 if result.returncode:raise RuntimeError('Map saved, but planning/upload failed. No navigation-ready confirmation. See error above; retry mapping.ps1 -Resume.')
 after=snapshot()
 if not after['valid'] or after['token']!=expected or after['route']!=expected:raise RuntimeError('Readback mismatch or map changed; rerun with -Resume')
 print('3/3 READY: mapped-cone S route verified on vehicle. Return car to recorded start; keep cones unchanged. No motor started.',flush=True)
 print('On vehicle: bash ~/duoia/start_forward_navigation.sh',flush=True)
 return 0

if __name__=='__main__':
 try:raise SystemExit(main())
 except Exception as exc:print('PIPELINE FAILED:',exc,flush=True);raise SystemExit(1)
