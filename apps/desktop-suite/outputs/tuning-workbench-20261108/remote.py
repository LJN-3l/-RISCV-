import os,sys,json,base64,threading,subprocess,ipaddress,math
from pathlib import Path
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'fixed-stops-20261115/duoia-mapping/transport'))
from duoia_vehicle_ssh import run
LOCK=threading.RLock()
def call(host,password,source,timeout=25):
 if not isinstance(password,str) or not password:raise ValueError('请输入车辆 SSH 密码')
 ip=ipaddress.ip_address(host)
 if ip.version!=4 or not ip.is_private or ip.is_loopback or ip.is_multicast:raise ValueError('请输入小车局域网 IPv4 地址')
 sys.path.insert(0,str(HERE.parent/'vehicle-console-20261128'))
 from vehicle_profiles import check_host,identity_guard,PROFILE,SSH_USERNAME,SSH_HOSTKEY
 check_host(str(ip));identity_guard('')
 with LOCK:
  os.environ['DUOIA_HOST']=str(ip);os.environ['DUOIA_SSH_PASSWORD']=password
  os.environ['DUOIA_SSH_USERNAME']=SSH_USERNAME;os.environ['DUOIA_SSH_HOSTKEY']=SSH_HOSTKEY
  os.environ['DUOIA_EXPECTED_SERIAL']=PROFILE['serial']
  try:q=run(source,timeout=timeout)
  except subprocess.TimeoutExpired:raise RuntimeError('SSH超时，请检查热点/IP/小车电源') from None
  if q.returncode:raise RuntimeError(q.stderr.decode(errors='replace')[-700:].replace(password,'[redacted]') if password else 'SSH失败')
  return json.loads(q.stdout)
def encoded(data):return repr(base64.b64encode(json.dumps(data).encode()).decode())
INVENTORY=r'''
from pathlib import Path
import json,os,time,subprocess,hashlib
r=Path.home()/'duoia';active=(r/'forward_current').resolve();pkg=(r/'route_packages/latest').resolve()
if (active/'vehicle_calibration.py').exists() and json.loads((r/'tuning/request.json').read_text()).get('vehicle'):
 import fcntl;config_lock=open('/tmp/duoia-config.lock','a');fcntl.flock(config_lock,fcntl.LOCK_SH|fcntl.LOCK_NB)
request_file=r/'tuning/request.json'
initial_stamp=hashlib.sha256(request_file.read_bytes()).hexdigest() if request_file.exists() else None
sys=__import__('sys');sys.path.insert(0,str(active))
from config import Config
from dataclasses import asdict
m=json.loads((pkg/'manifest.json').read_text());effective=m['config'];tuning=None
if (active/'tuning_runtime.py').exists():
 from tuning_runtime import TuningRuntime
 tm=TuningRuntime(Config(**effective));effective=asdict(tm.cfg);tuning=tm.status()
runs=[]
for p in sorted((r/'runs').glob('forward-*'),reverse=True)[:30]:
 f=p/'control.jsonl'
 if not f.exists() or not (p/'source.json').exists():continue
 with f.open('rb') as stream:
  stream.seek(max(0,f.stat().st_size-131072));tail=stream.read().splitlines()
 rows=[]
 for s in tail:
  try:rows.append(json.loads(s))
  except ValueError:pass
 if not rows:continue
 last=rows[-1];proc=Path('/proc')/p.name.rsplit('-',1)[-1]/'cmdline'
 running=proc.exists() and b'vehicle_launch.py' in proc.read_bytes()
 runs.append(dict(id=p.name,size=f.stat().st_size,mtime=f.stat().st_mtime,running=running,stable=time.time()-f.stat().st_mtime>8,last=last,complete=last.get('reason') in ('finished','tasks_incomplete')))
request_file=r/'tuning/request.json'
request_stamp=hashlib.sha256(request_file.read_bytes()).hexdigest() if request_file.exists() else None
assert request_stamp==initial_stamp,'读取期间参数发生变化，请重试'
test_presets=None
if (active/'fixed_route_stops.py').exists():
 import fixed_route_stops as fixed
 if getattr(fixed,'TEST_PRESET_SUPPORTED',False):test_presets=fixed.read_test_presets(r/'tuning/test-presets.json')
if (active/'vehicle_calibration.py').exists() and json.loads((r/'tuning/request.json').read_text()).get('vehicle'):
 from tuning_schema import digest
 extra=json.loads(request_file.read_text())['vehicle'];extra.setdefault('brake_pwm',1356);extra.setdefault('zebra_brake_reverse_s',.25);effective.update(extra)
 for status in [tuning]+[row['last']['tuning'] for row in runs if row['last'].get('tuning')]:
  for key in ('values','effective_values'):
   if key in status:status[key].update(extra);status['hash' if key=='values' else 'effective_hash']=digest(status[key])
 runs=[row for row in runs if json.loads((r/'runs'/row['id']/'source.json').read_text())['release']==str(active)]
turn_zones=None
if (active/'turn_compensation.py').exists():
 import numpy as np
 from turn_compensation import large_turns
 turn_zones=large_turns(np.load(pkg/'route.npy'))
print(json.dumps(dict(turn_zones=turn_zones,test_presets=test_presets,request_stamp=request_stamp,release=str(active),package=str(pkg),route_hash=hashlib.sha256((pkg/'route.npy').read_bytes()).hexdigest(),map_hash=hashlib.sha256((pkg/'map.pgm').read_bytes()).hexdigest(),config=effective,tuning=tuning,vehicle_monotonic=time.monotonic(),hook_installed=(active/'tuning_runtime.py').exists(),motor_port_idle=subprocess.run(['fuser','/dev/car'],capture_output=True).returncode==1,runs=runs)))
'''

def test_presets_source(enabled=None,seconds=None):
 if enabled is not None and type(enabled) is not bool:raise ValueError('测试开关必须为布尔值')
 if seconds is not None and (enabled is None or type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<0):
  raise ValueError('最长等待时间必须是非负秒数')
 return r'''
from pathlib import Path
import json,sys,fcntl,os,time
r=Path.home()/'duoia';active=(r/'forward_current').resolve()
sys.path.insert(0,str(active))
from fixed_route_stops import TEST_PRESET_SUPPORTED,read_test_presets
assert TEST_PRESET_SUPPORTED,'车端尚未支持测试预设'
enabled=ENABLED
seconds=SECONDS
p=r/'tuning/test-presets.json'
if enabled is not None:
 lock=open('/tmp/duoia-mission.lock','a')
 try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
 except BlockingIOError:raise ValueError('导航/建图运行中，请结束本轮后再修改测试预设')
 assert (r/'forward_current').resolve()==active,'车端版本已改变，请重新读取'
 p.parent.mkdir(exist_ok=True)
 previous=read_test_presets(p);value=dict(previous,traffic_wait_timeout_enabled=enabled)
 if seconds is not None:
  if 'traffic_wait_timeout_s' not in previous:raise ValueError('该车当前版本只支持固定10秒')
  value['traffic_wait_timeout_s']=seconds
 tmp=p.with_name('test-presets.tmp-'+str(os.getpid()));tmp.write_text(json.dumps(value));tmp.replace(p)
 with (p.parent/'test-presets-history.jsonl').open('a') as f:f.write(json.dumps(dict(at=time.time(),previous=previous,value=value))+'\n')
print(json.dumps(dict(release=str(active),presets=read_test_presets(p),saved=enabled is not None)))
'''.replace('ENABLED',repr(enabled)).replace('SECONDS',repr(seconds))
def fetch_source(run_id):
 return r'''
from pathlib import Path
import json,re,hashlib,base64
name=NAME
assert re.fullmatch(r'forward-[0-9]{8}-[0-9]{6}-[0-9]+',name)
r=Path.home()/'duoia';p=r/'runs'/name;source=json.loads((p/'source.json').read_text());pkg=Path(source['package']).resolve()
assert pkg.is_relative_to((r/'route_packages').resolve())
files={}
for n in ['control.jsonl','source.json','stop-correction.jsonl','crosswalk.jsonl','traffic_light.jsonl']:
 if (p/n).exists():
  b=(p/n).read_bytes();files[n]=dict(data=base64.b64encode(b).decode(),sha256=hashlib.sha256(b).hexdigest())
for n in ['route.npy','map.pgm','map.json','manifest.json']:
 b=(pkg/n).read_bytes()
 if n in source['manifest']['assets']:assert hashlib.sha256(b).hexdigest()==source['manifest']['assets'][n]
 files[n]=dict(data=base64.b64encode(b).decode(),sha256=hashlib.sha256(b).hexdigest())
print(json.dumps(files))
'''.replace('NAME',repr(run_id))
def speed_input_range_source(expected_release):
 return r'''
from pathlib import Path
import json,fcntl,subprocess,os,re
r=Path.home()/'duoia';active=(r/'forward_current').resolve()
assert str(active)==EXPECTED_RELEASE,'车端版本已变化，请刷新重试'
p=active/'tuning_schema.py';original=p.read_bytes();source=original.decode('utf-8')
ns={};exec(compile(source,str(p),'exec'),ns)
keys={'rpp_lateral_accel','rpp_min_speed','rpp_preview_distance','acceleration','deceleration','speed_kp','speed_ki','forward_pwm','forward_min','forward_max','startup_pwm','startup_boost_s'}
changed=any(s.get('max') is not None for s in ns['SCHEMA'] if s['key'] in keys)
if changed:
 lock=open('/tmp/duoia-mission.lock','a')
 try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
 except BlockingIOError:raise ValueError('请结束本轮后再更新速度参数范围')
 assert subprocess.run(['fuser','/dev/car'],capture_output=True).returncode==1,'车辆运行中，请结束本轮后再更新'
 lines=source.splitlines(True)
 found=set()
 for i,line in enumerate(lines):
  match=re.search(r"dict\(key='([^']+)'",line)
  if match and match[1] in keys:
   assert re.search(r'(?<!_)max=[^,]+,',line),'车端校验格式已变化，请人工核对'
   lines[i]=re.sub(r'(?<!_)max=[^,]+,','max=None,',line,count=1);found.add(match[1])
 assert found==keys,'车端参数字段不匹配'
 updated=''.join(lines)
 candidate={};exec(compile(updated,str(p),'exec'),candidate)
 before=[dict(s) for s in ns['SCHEMA']]
 for field in before:
  if field['key'] in keys:field['max']=None
 assert candidate['SCHEMA']==before,'出现无关参数改动'
 request=r/'tuning/request.json'
 if request.exists():candidate['request_check'](json.loads(request.read_text()))
 backup=p.with_name('tuning_schema.py.before-speed-input-unlimited')
 if not backup.exists():backup.write_bytes(original)
 assert p.read_bytes()==original,'文件被并发修改'
 tmp=p.with_name(p.name+'.tmp-'+str(os.getpid()));tmp.write_bytes(updated.encode('utf-8'));tmp.replace(p)
 for cache in (active/'__pycache__').glob('tuning_schema.*.pyc'):cache.unlink()
print(json.dumps(dict(updated=changed,unlimited_keys=sorted(keys),release=str(active))))
'''.replace('EXPECTED_RELEASE',repr(expected_release))

def deploy_source(request,expected_release,expected_context=None):
 if os.environ.get('DUOIA_VEHICLE')=='backup':
  from tuning_schema import EXTRA_SCHEMA,digest,validate
  values=validate(request['values']);extra={s['key']:values.pop(s['key'],s.get('default')) for s in EXTRA_SCHEMA}
  request=dict(request,values=values,hash=digest(values),vehicle=extra)
  if request['mode']!='next_run':raise ValueError('备用车标定和任务参数仅支持下一轮生效')
 old_caps=dict(rpp_lateral_accel=4,rpp_min_speed=2,rpp_preview_distance=6,acceleration=.8,deceleration=1.2,speed_kp=80,speed_ki=15,forward_pwm=1562,forward_min=1562,forward_max=1562,startup_pwm=1562,startup_boost_s=.4)
 preflight=speed_input_range_source(expected_release) if any(request.get('values',{}).get(k,0)>cap for k,cap in old_caps.items()) else ''
 if os.environ.get('DUOIA_VEHICLE')=='backup':preflight=''
 # Keep the SSH reply a single JSON object; the migration is checked separately.
 if preflight:preflight=preflight[:preflight.rfind('print(json.dumps(')]+'\n'
 if os.environ.get('DUOIA_VEHICLE')!='backup' and request.get('values',{}).get('steering_right_pwm',1050)<1000:
  patch=(HERE/'install_right_range.py').read_text(encoding='utf-8-sig')
  preflight+=patch+"\n_active=(Path.home()/'duoia/forward_current').resolve()\nassert str(_active)=="+repr(expected_release)+"\ninstall_right_range(_active)\n"
 return preflight+r'''
from pathlib import Path
import sys,json,base64,os,fcntl,hashlib
d=json.loads(base64.b64decode(PAYLOAD));r=Path.home()/'duoia';active=(r/'forward_current').resolve()
assert str(active)==d['expected_release'],'车端版本已变化，请刷新后重试'
sys.path.insert(0,str(active));from tuning_schema import request_check
request_check(d['request'])
if 'vehicle' in d['request']:
 from vehicle_calibration import validate_vehicle
 config_lock=open('/tmp/duoia-config.lock','a');fcntl.flock(config_lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
 mission=open('/tmp/duoia-mission.lock','a');fcntl.flock(mission,fcntl.LOCK_EX|fcntl.LOCK_NB)
 assert __import__('subprocess').run(['fuser','/dev/car','/dev/laser','/dev/imu'],capture_output=True).returncode==1,'车辆设备被占用'
 validate_vehicle(d['request']['vehicle'],d['request']['values'],r/'route_packages/latest')
pkg=(r/'route_packages/latest').resolve();manifest=json.loads((pkg/'manifest.json').read_text())
from config import Config
driver_cfg=Config(**manifest['config'])
if (active/'driver_limits.py').exists():
 from driver_limits import driver_config
 driver_cfg=driver_config(driver_cfg)
driver_limit=driver_cfg.forward_max
assert d['request']['values']['forward_max']<=driver_limit,'草稿可保存，但PWM超过车端启动驱动上限 '+str(driver_limit)+'；需先调整启动配置，未下发本版本'
t=r/'tuning';t.mkdir(exist_ok=True);lock=open(t/'write.lock','a');fcntl.flock(lock,fcntl.LOCK_EX)
context=d.get('expected_context')
if context is not None:
 assert str((r/'forward_current').resolve())==d['expected_release'],'车端版本已变化'
 assert str((r/'route_packages/latest').resolve())==context['package'],'路线包已变化，请重新预览'
 f=t/'request.json';stamp=hashlib.sha256(f.read_bytes()).hexdigest() if f.exists() else None
 assert stamp==context['request_stamp'],'车载请求已变化，请刷新建议后重试'
version=t/(d['request']['id']+'.json');data=json.dumps(d['request'],sort_keys=True,indent=2)
if version.exists():
 old=json.loads(version.read_text());assert old['hash']==d['request']['hash'] and old.get('vehicle')==d['request'].get('vehicle'),'版本号冲突'
else:version.write_text(data)
if 'vehicle' in d['request']:
 backup=t/('request.before-'+str(__import__('time').time_ns())+'.json');backup.write_bytes((t/'request.json').read_bytes())
tmp=t/('request.tmp-'+str(os.getpid()));tmp.write_text(data);tmp.replace(t/'request.json')
print(json.dumps(dict(saved=True,requested=d['request']['id'],hash=d['request']['hash'],mode=d['request']['mode'],note='请求已写入；生效以控制器日志确认')))
'''.replace('PAYLOAD',encoded(dict(request=request,expected_release=expected_release,expected_context=expected_context)))
