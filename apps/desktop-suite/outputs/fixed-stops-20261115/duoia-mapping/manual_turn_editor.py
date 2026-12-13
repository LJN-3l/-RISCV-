"""Mapping IDE bridge for route-bound steering intervals; never starts navigation."""
from pathlib import Path
import base64,hashlib,io,json
import numpy as np
from PIL import Image
from duoia_vehicle_ssh import run,check_result

REMOTE = r'''
from pathlib import Path
import sys,json,hashlib,base64,fcntl,subprocess,time,os
import numpy as np
root=Path.home()/'duoia';active=(root/'forward_current').resolve();pkg=(root/'route_packages/latest').resolve()
sys.path.insert(0,str(active))
from turn_compensation import large_turns
from manual_turn_compensation import load,validate,route_key,SETTINGS
def revision():return hashlib.sha256(SETTINGS.read_bytes()).hexdigest() if SETTINGS.exists() else 'none'
'''

def action(ide,profile,data_dir,data):
    if profile['id']!='backup':raise ValueError('手动定点补偿目前仅用于备用车')
    with ide.lock:
        if ide.busy():raise ValueError('请先结束建图、规划或上传，再编辑补偿')
        import vehicle_profiles as vehicles
        ide.credentials({'host':vehicles.saved_host()})
        if data.get('action')=='read':
            source=REMOTE+r'''
locks=[open('/tmp/duoia-config.lock','a'),open(root/'tuning/write.lock','a')]
for lock in locks:fcntl.flock(lock,fcntl.LOCK_SH)
path=np.load(pkg/'route.npy');cfg=load(path);settings=json.loads((root/'tuning/request.json').read_text()).get('values',{})
print(json.dumps(dict(package=pkg.name,release=str(active),route_key=route_key(path),revision=revision(),manual=cfg,auto=large_turns(path),auto_settings={k:v for k,v in settings.items() if k.startswith(('turn_left_','turn_right_','steering_left_scale','steering_right_scale'))},assets={n:base64.b64encode((pkg/n).read_bytes()).decode() for n in ['route.npy','map.pgm','map.json']})))
'''
        elif data.get('action')=='save':
            payload=base64.b64encode(json.dumps(data,allow_nan=False).encode()).decode()
            source=REMOTE+"\nd=json.loads(base64.b64decode("+repr(payload)+"))\n"+r'''
locks=[open('/tmp/duoia-config.lock','a'),open('/tmp/duoia-mission.lock','a'),open(root/'tuning/write.lock','a')]
for lock in locks:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
assert subprocess.run(['fuser','/dev/car'],capture_output=True).returncode==1,'车辆正在运行；停车后保存，下一轮生效'
assert (root/'forward_current').resolve()==active and (root/'route_packages/latest').resolve()==pkg,'车辆路线已变化，请重新读取'
assert d.get('revision')==revision(),'补偿已被其他页面修改，请重新读取'
path=np.load(pkg/'route.npy');cfg=validate(d['manual'],path)
if SETTINGS.exists():
 backup=root/'tuning/manual_turn_history';backup.mkdir(exist_ok=True)
 (backup/(str(time.time_ns())+'.json')).write_bytes(SETTINGS.read_bytes())
tmp=SETTINGS.with_name('manual_turn_zones.tmp-'+str(os.getpid()))
tmp.write_text(json.dumps(cfg,ensure_ascii=False,indent=2));tmp.replace(SETTINGS)
assert load(path)['zones']==cfg['zones']
print(json.dumps(dict(saved=True,revision=revision(),manual=dict(cfg,status='ready'),package=pkg.name)))
'''
        else:raise ValueError('未知补偿操作')
        q=run(source,timeout=35);check_result(q);result=json.loads(q.stdout)
    if 'assets' in result:
        assets={n:base64.b64decode(v) for n,v in result.pop('assets').items()}
        path=np.load(io.BytesIO(assets['route.npy']));arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(path[:,:2],axis=0),axis=1))]
        result['route']=np.column_stack([path[:,:2],arc,path[:,2],path[:,4]]).tolist()
        meta=json.loads(assets['map.json']);im=Image.open(io.BytesIO(assets['map.pgm']))
        folder=Path(data_dir)/'planner/packages'/('manual-route-'+hashlib.sha256(assets['map.pgm']).hexdigest())
        folder.mkdir(parents=True,exist_ok=True);im.save(folder/'manual-map.png')
        result['map']=dict(origin=meta['origin'],resolution=meta['resolution'],width=im.width,height=im.height,url='/planner/packages/'+folder.name+'/manual-map.png')
    return result
