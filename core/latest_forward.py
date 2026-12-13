"""每次读取最新路线，并要求它来自当前最新建图；拒绝旧图回退。"""
import json,os,sys,hashlib
from pathlib import Path
root=Path.home()/'duoia'
if '--no-crosswalk' in sys.argv:
 if '--crosswalk' in sys.argv:raise SystemExit('Choose --crosswalk or --no-crosswalk, not both')
 sys.argv.remove('--no-crosswalk')
elif '--crosswalk' not in sys.argv:sys.argv.append('--crosswalk')
if '--package' not in sys.argv:
 package=root/'route_packages/latest'
 if not (package/'source-map-token.json').is_file():
  failure=root/'route_packages/latest_failure.json'
  if failure.is_file():
   detail=json.loads(failure.read_text())
   if detail.get('source_map_token')==json.loads((root/'maps/latest.json').read_text()):
    raise SystemExit('Latest map planning failed at stage '+str(detail.get('stage'))+': '+detail.get('error','unknown')+'; no route was uploaded.')
  raise SystemExit('Latest map saved but PC planning/upload has not finished. Run prepare_and_upload.py on PC.')
 token=json.loads((root/'maps/latest.json').read_text())
 if json.loads((package/'source-map-token.json').read_text())!=token:
  failure=root/'route_packages/latest_failure.json'
  if failure.is_file():
   detail=json.loads(failure.read_text())
   if detail.get('source_map_token')==token:
    raise SystemExit('Latest map '+Path(token['directory']).name+' saved; planning failed at stage '+str(detail.get('stage','preparation'))+': '+detail.get('error','unknown')+'. No matching route uploaded; old route will not run. Retry mapping.ps1 -Resume after resolving this cause.')
  raise SystemExit('New map has no matching route yet. Finish PC planning; old route will not run.')
 folder=Path(token['directory'])
 for name in ('map.pgm','map.json','start_pose.json'):
  if hashlib.sha256((folder/name).read_bytes()).hexdigest()!=token['sha256'][name]:raise SystemExit('Map changed after save')
 sys.argv.extend(['--package',str(package.resolve())])
from route_package import load
from mapped_route_policy import validate_manifest
package=Path(sys.argv[sys.argv.index('--package')+1])
grid,path,manifest=load(package);validate_manifest(path,manifest,grid.cfg)
if '--check-only' in sys.argv:
 if '--crosswalk' in sys.argv:
  from brake_driver import driver_command
  driver_command(Path(__file__).resolve().parent,grid.cfg)
  import hashlib
  from crosswalk_yolo import CROSSWALK_EP_SHA
  model=Path(sys.argv[sys.argv.index('--crosswalk-model')+1]) if '--crosswalk-model' in sys.argv else root/'light_preview/models/v2-20261018/crosswalk-640-v2-ep-int8.q.onnx'
  if hashlib.sha256(model.read_bytes()).hexdigest()!=CROSSWALK_EP_SHA:raise ValueError('Crosswalk model mismatch')
  print('VALIDATED mapped S route + crosswalk bbox stop; model checksum checked; no motor')
 else:print('VALIDATED mapped S route; fixed tracking; no camera; no motor')
 raise SystemExit(0)

here=Path(__file__).resolve().parent
os.execv('/bin/bash',['bash',str(here/'start_forward.sh'),*sys.argv[1:]])
