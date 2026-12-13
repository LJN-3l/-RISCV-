"""Local workstation. Never launches navigation, stops processes, or publishes PWM."""
from pathlib import Path
from http.server import ThreadingHTTPServer,BaseHTTPRequestHandler
import json,threading,time,os,secrets,hashlib,base64,ipaddress,webbrowser,sys,csv,io
from urllib.parse import urlparse,parse_qs
sys.path.insert(0,str(Path(__file__).resolve().parent))
from tuning_schema import SCHEMA,validate,extract,digest
from analysis import analyze
import round_fit
import recommendation_apply
import remote
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'vehicle-console-20261128'))
import vehicle_profiles as vehicles
PROFILE=vehicles.PROFILE
DATA=HERE/os.environ.get('TUNING_DATA_DIR','data-speed-unlocked' if PROFILE['id']=='main' else 'data-backup')
for name in ('versions','runs'): (DATA/name).mkdir(parents=True,exist_ok=True)
TOKEN=secrets.token_urlsafe(32);PORT=int(os.environ.get('TUNING_PORT',str(PROFILE['tuning_port'])));MUTEX=threading.RLock();WAKE=threading.Event()
settings=json.loads((DATA/'settings.json').read_text()) if (DATA/'settings.json').exists() else dict(host='',monitor=True)
settings['host']=vehicles.saved_host()
password=os.environ.get('DUOIA_SSH_PASSWORD','');connection_generation=0
STATE=dict(online=False,error=None,last_poll=None,busy=False,vehicle=None,notice=None)
APPLY_LOCK=threading.Lock()
def atomic(path,data):
 path=Path(path);tmp=path.with_name(path.name+'.tmp-'+secrets.token_hex(4));tmp.write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8');tmp.replace(path)
def clean(value):
 if isinstance(value,float) and not __import__('math').isfinite(value):return None
 if isinstance(value,list):return [clean(x) for x in value]
 if isinstance(value,dict):return {k:clean(v) for k,v in value.items()}
 return value
_index_lock=threading.RLock()
_file_index={}

def indexed_json(path, summary=False):
 stat=path.stat()
 stamp=(stat.st_mtime_ns,stat.st_size)
 with _index_lock:
  cached=_file_index.get(path)
  if cached and cached[0]==stamp:return cached[1]
  value=json.loads(path.read_text(encoding='utf-8'))
  if summary:
   value={k:v for k,v in value.items() if k not in ('records','route','corrections','events')}
  _file_index[path]=(stamp,value)
  return value

def versions():
 return [indexed_json(p) for p in sorted((DATA/'versions').glob('*.json'))]

def reports():
 return [indexed_json(p,summary=True) for p in sorted((DATA/'runs').glob('*/report.json'),reverse=True)]

def save_version(name,values,note=''):
 values=validate(values);old=versions();number=max([v.get('number',0) for v in old],default=0)+1;identifier=f'v{number:04d}-{digest(values)[:8]}'
 v=dict(id=identifier,number=number,name=str(name)[:80] or identifier,note=str(note)[:500],values=values,hash=digest(values),created=time.time())
 atomic(DATA/'versions'/(identifier+'.json'),v);return v
def refresh_report(folder):
 result=clean(analyze(folder));atomic(folder/'report.json',result);return result
def refresh_comparisons():
 summaries=reports()
 for row in summaries:
  candidates=[r for r in summaries if r['id']<row['id'] and r['outcome']=='finished' and r['annotation']['validity'] not in ('invalid','intervention','contact')]
  candidates.sort(key=lambda r:(r['route_hash']==row['route_hash'],r['map_hash']==row['map_hash'],r['id']),reverse=True)
  prior=candidates[0] if candidates else None
  comparison=None
  if prior:
   current_values=row['parameters'][-1]['values'];old_values=prior['parameters'][-1]['values']
   comparison=dict(baseline_id=prior['id'],same_route=prior['route_hash']==row['route_hash'],same_map=prior['map_hash']==row['map_hash'],baseline_validity=prior['annotation']['validity'],parameter_diff={k:dict(before=old_values.get(k),after=v) for k,v in current_values.items() if v!=old_values.get(k)},baseline_metrics=prior['metrics'],selection='优先上一轮相同路线，其次相同地图；排除标记作废、干预或接触的对照轮')
  if row.get('comparison')!=comparison:
   path=DATA/'runs'/row['id']/'report.json';report=json.loads(path.read_text(encoding='utf-8'));report['comparison']=comparison;atomic(path,report)
def sync_once():
 global STATE
 with MUTEX:
  if STATE['busy']:return
  host=settings['host'];pw=password;gen=connection_generation;STATE['busy']=True
 try:
  info=remote.call(host,pw,remote.INVENTORY)
  with MUTEX:
   if gen!=connection_generation:return
   STATE.update(online=True,error=None,last_poll=time.time(),vehicle=info)
   if not versions():save_version('V1 · 当前车端参数',extract(info['config']),'从小车当前生效入口和路线包读取；第一版不可覆盖。')
  archived_any=False
  for run in info['runs']:
   if run['running'] or not run['stable']:continue
   folder=DATA/'runs'/run['id'];marker=folder/'download.json'
   if marker.exists() and json.loads(marker.read_text()).get('remote_size')==run['size']:continue
   files=remote.call(host,pw,remote.fetch_source(run['id']),timeout=60)
   with MUTEX:
    if gen!=connection_generation:return
   folder.mkdir(exist_ok=True)
   for n,f in files.items():
    blob=base64.b64decode(f['data']);assert hashlib.sha256(blob).hexdigest()==f['sha256'];(folder/n).write_bytes(blob)
   atomic(marker,dict(host=host,fetched=time.time(),remote_size=run['size'],remote_mtime=run['mtime'],sha256={n:f['sha256'] for n,f in files.items()},terminal_record=run['complete']))
   report=refresh_report(folder)
   archived_any=True
   with MUTEX:
    if STATE['notice'] is None or run['id']>STATE['notice']['id']:
     STATE['notice']=dict(id=run['id'],at=time.time(),message='新一轮日志已归档并生成参数对比',outcome=report['outcome'])
  if archived_any:
   refresh_comparisons()
   recommendation=round_fit.build(DATA);round_fit.save(DATA,recommendation)
 except Exception as e:
  with MUTEX:
   if gen==connection_generation:STATE.update(online=False,error=str(e)[:700],last_poll=time.time())
 finally:
  with MUTEX:STATE['busy']=False
def monitor():
 while True:
  if settings.get('monitor') and password:sync_once()
  WAKE.wait(8);WAKE.clear()
def state():
 with MUTEX:
  v=STATE.get('vehicle');slim=None
  if v:
   live=next((r['last'] for r in v['runs'] if r['running']),None)
   slim={k:v[k] for k in ('release','package','config','tuning','hook_installed','motor_port_idle')};slim['turn_zones']=v.get('turn_zones');slim['test_presets']=v.get('test_presets');slim['live']=live;slim['runs_remote']=[{k:r[k] for k in ('id','running','complete','stable')} for r in v['runs']]
  snapshot=dict(**{k:v for k,v in STATE.items() if k!='vehicle'},vehicle=slim,settings=dict(settings),password_set=bool(password),vehicle_profile=PROFILE['id'])
 return dict(**snapshot,versions=versions(),runs=reports())

def parameter_snapshot(info,host):
 """Separate a live controller acknowledgement from a next-launch configuration."""
 active=[r for r in info['runs'] if r['running']]
 if len(active)>1:raise ValueError('检测到多个导航进程，无法确定唯一生效参数')
 startup=info.get('tuning') or dict(version='package-default',values=extract(info['config']))
 live=active[0] if active else None
 if live:
  age=info['vehicle_monotonic']-live['last'].get('monotonic_stamp',-1e20)
  if not 0<=age<=2:raise ValueError('导航进程仍在，但控制器日志超过2秒未更新；不能确认当前生效参数')
  current=live['last'].get('tuning')
  if not current:raise ValueError('运行中的控制器没有参数回报，不能用下次启动配置冒充')
 else:current=startup;age=None
 requested=validate(current['values'])
 if current.get('hash') and current['hash']!=digest(requested):raise ValueError('车载参数哈希不一致，请重新读取')
 values=validate(current.get('effective_values') or requested);actual_hash=digest(values)
 if current.get('effective_hash') and current['effective_hash']!=actual_hash:raise ValueError('车载生效参数哈希不一致，请重新读取')
 return dict(read_at=time.time(),host=host,release=info['release'],package=info['package'],
             source='live_controller' if live else 'next_launch',run_id=live['id'] if live else None,
             feedback_age_s=age,version=current['version'],hash=actual_hash,values=values,
             request_hash=current.get('hash'),next_launch_version=startup['version'],next_launch_values=startup.get('effective_values') or startup['values'],
             pending_version=current.get('pending_version'),pending_mode=current.get('pending_mode'),
             error=current.get('error') or startup.get('error'),motor_port_idle=info['motor_port_idle'])

def read_vehicle_parameters():
 with MUTEX:host=settings['host'];pw=password;gen=connection_generation
 info=remote.call(host,pw,remote.INVENTORY)
 snapshot=parameter_snapshot(info,host)
 with MUTEX:
  if gen!=connection_generation:raise ValueError('连接已改变，请重新读取参数')
  STATE.update(online=True,error=None,last_poll=time.time(),vehicle=info)
 return snapshot

def prior_application(result):
 for f in (DATA/'recommendation-applied').glob('*.json'):
  r=json.loads(f.read_text(encoding='utf-8'))
  if r.get('base_run')==result['base_run'] and r.get('input_fingerprint')==result['input_fingerprint']:return r
 return None

def apply_recommendation(d):
 vehicles.require_deploy_support()
 # Serialize clicks; persist the receipt so a repeated browser request cannot
 # apply another relative step, even after a workstation restart.
 with APPLY_LOCK:
  receipt_dir=DATA/'recommendation-applied';receipt_dir.mkdir(exist_ok=True)
  token=str(d.get('preview_token',''))
  if len(token)!=64 or any(c not in '0123456789abcdef' for c in token):raise ValueError('无效建议预览')
  receipt=receipt_dir/(token+'.json')
  if receipt.exists():return json.loads(receipt.read_text(encoding='utf-8'))
  result=round_fit.build(DATA,d['run'],d.get('focus','auto'))
  if prior_application(result):raise ValueError('该轮建议已经下发，请先跑下一轮再计算，避免重复叠加改动')
  with MUTEX:host=settings['host'];pw=password;gen=connection_generation
  info=remote.call(host,pw,remote.INVENTORY)
  preview=recommendation_apply.preview(result,info,host)
  if not preview or preview['token']!=token:raise ValueError('日志、车载参数或版本已变化，请重新拟合预览后再应用')
  with MUTEX:
   if gen!=connection_generation:raise ValueError('连接已改变，请重新预览')
   s=preview['change']
   v=save_version('局部探索 '+result['base_run'],preview['values'],
       s['label']+': '+str(s['before'])+' → '+str(s['after'])+'；局部探索，下一轮验证；不改速度')
   request=dict(schema=1,id=v['id'],hash=v['hash'],values=v['values'],mode='next_run',created=time.time())
   reply=remote.call(host,pw,remote.deploy_source(request,info['release'],
       dict(package=info['package'],request_stamp=info['request_stamp'])))
  reply=dict(reply,version=v['id'],change=s,base_run=result['base_run'],preview_token=token,input_fingerprint=result['input_fingerprint'])
  atomic(receipt,reply)
  with (DATA/'deployments.jsonl').open('a',encoding='utf-8') as f:
   f.write(json.dumps(dict(at=time.time(),host=host,mode='next_run',version=v['id'],
       recommendation=preview,reply=reply),ensure_ascii=False)+'\n')
  WAKE.set()
  return reply

class Handler(BaseHTTPRequestHandler):
 def log_message(self,*args):pass
 def send(self,status,data,kind='application/json; charset=utf-8',attachment=None):
  blob=json.dumps(clean(data),ensure_ascii=False,allow_nan=False).encode() if kind.startswith('application/json') else data
  self.send_response(status);self.send_header('Content-Type',kind);self.send_header('Content-Length',str(len(blob)));self.send_header('Cache-Control','no-store');self.send_header('X-Content-Type-Options','nosniff');self.send_header('Referrer-Policy','no-referrer')
  if attachment:self.send_header('Content-Disposition','attachment; filename="'+attachment+'"')
  self.end_headers();self.wfile.write(blob)
 def folder(self,identifier):
  import re
  if not re.fullmatch(r'forward-[0-9]{8}-[0-9]{6}-[0-9]+',identifier):raise ValueError('无效轮次')
  return DATA/'runs'/identifier
 def do_GET(self):
  try:
   if self.headers.get('Host') not in (f'127.0.0.1:{PORT}',f'localhost:{PORT}'):return self.send(403,dict(error='无效本地主机'))
   url=urlparse(self.path);q=parse_qs(url.query)
   if url.path=='/api/bootstrap':return self.send(200,dict(token=TOKEN,schema=SCHEMA,state=state(),features=dict(vehicle_parameters=True,speed_input_unlimited=True,graceful_shutdown=True)))
   if url.path=='/api/state':return self.send(200,state())
   if url.path=='/api/vehicle-profile':return self.send(200,vehicles.public('tuning'))
   if url.path=='/vehicle-profile.js':return self.send(200,vehicles.script(),'text/javascript; charset=utf-8')
   if url.path=='/api/recommendation':
    identifier=q.get('id',[None])[0]
    if identifier:self.folder(identifier)
    recommendation=round_fit.build(DATA,identifier,q.get('focus',['auto'])[0]);round_fit.save(DATA,recommendation)
    with MUTEX:info=STATE.get('vehicle')
    recommendation['apply_preview']=recommendation_apply.preview(recommendation,info,settings['host']) if STATE['online'] else None
    recommendation['application']=prior_application(recommendation)
    if recommendation['application']:recommendation['apply_preview']=None
    recommendation['vehicle_context']=dict(known=bool(info),release=info.get('release') if info else None,
        same_release=info.get('release')==recommendation['base_release'] if info else None,
        next_launch_gyro_enabled=(info.get('config') or {}).get('gyro_enabled',0) if info else None,
        next_launch_version=(info.get('tuning') or {}).get('version') if info else None,
        note='建议基于所选实测轮次；载入草稿后仍需核对当前车载参数。新路线或控制版本不能直接沿用模型。')
    return self.send(200,recommendation)
   if url.path in ('/api/run','/api/export'):
    f=self.folder(q['id'][0]);r=json.loads((f/'report.json').read_text(encoding='utf-8'))
    if url.path=='/api/run':return self.send(200,r)
    if q.get('format',['json'])[0]=='csv':
     output=io.StringIO();keys=['t','target','speed','speed_error','pwm','steering','lateral','heading_error_deg','reference_yaw_rate','odom_yaw_rate','index','reason','version','parameter_hash'];w=csv.DictWriter(output,fieldnames=keys,extrasaction='ignore');w.writeheader();w.writerows(r['records']);return self.send(200,('\ufeff'+output.getvalue()).encode(),'text/csv; charset=utf-8',f.name+'.csv')
    return self.send(200,r,attachment=f.name+'.json')
   if url.path=='/health':return self.send(200,dict(ok=True,pid=os.getpid(),port=PORT,vehicle_profile=PROFILE['id'],console_root=os.environ.get('DUOIA_CONSOLE_ROOT','')))
   files={'/':'index.html','/app.js':'app.js','/parameter-guide.js':'parameter-guide.js','/style.css':'style.css','/round-fit-ui.js':'round-fit-ui.js','/test-presets.js':'test-presets.js'}
   if url.path not in files:return self.send(404,dict(error='Not found'))
   file=HERE/'static'/files[url.path];kind={'.html':'text/html; charset=utf-8','.js':'text/javascript; charset=utf-8','.css':'text/css; charset=utf-8'}[file.suffix];self.send(200,vehicles.html(file.read_bytes()) if file.suffix=='.html' else file.read_bytes(),kind)
  except Exception as e:self.send(400,dict(error=str(e)))
 def do_POST(self):
  global password,connection_generation
  try:
   origin=self.headers.get('Origin');host=self.headers.get('Host')
   if host not in (f'127.0.0.1:{PORT}',f'localhost:{PORT}') or (origin and origin not in (f'http://127.0.0.1:{PORT}',f'http://localhost:{PORT}')) or self.headers.get('X-Workbench-Token')!=TOKEN:return self.send(403,dict(error='本地请求校验失败'))
   length=int(self.headers.get('Content-Length','0'))
   if not 0<length<=20000:raise ValueError('请求长度错误')
   d=json.loads(self.rfile.read(length));path=urlparse(self.path).path
   if path=='/api/shutdown':
    if d:raise ValueError('关闭操作不接受参数')
    self.send(200,dict(stopped=True));threading.Thread(target=self.server.shutdown,daemon=True).start();return
   if path=='/api/vehicle-parameters':return self.send(200,read_vehicle_parameters())
   if path in ('/api/acceleration-range','/api/speed-input-range'):
    if d:raise ValueError('此操作不接受参数值')
    with MUTEX:
     info=STATE.get('vehicle');host=settings['host'];pw=password
     if not info or not STATE['online']:raise ValueError('请先连接小车')
     release=info['release']
    reply=remote.call(host,pw,remote.speed_input_range_source(release))
    WAKE.set();return self.send(200,reply)
   if path=='/api/test-presets':
    if set(d)-{'enabled','seconds'} or ('enabled' in d and type(d['enabled']) is not bool) or ('seconds' in d and d['seconds'] is None):raise ValueError('无效测试预设')
    with MUTEX:host=settings['host'];pw=password
    reply=remote.call(host,pw,remote.test_presets_source(d.get('enabled'),d.get('seconds')))
    WAKE.set();return self.send(200,reply)
   if path=='/api/apply-recommendation':return self.send(200,apply_recommendation(d))
   if path=='/api/vehicle-address':
    address=vehicles.check_host(d['host'])
    with MUTEX:
     if STATE['busy']:raise ValueError('正在同步车辆，请稍后保存地址')
     reply=vehicles.save_host(address)
     if address!=settings['host']:
      connection_generation+=1;password='';STATE.update(online=False,vehicle=None,error=None)
     settings['host']=address;atomic(DATA/'settings.json',settings)
    return self.send(200,reply)
   if path=='/api/connect':
    address=str(ipaddress.ip_address(d['host']));vehicles.check_host(address)
    supplied_password=d.get('password','')
    if not isinstance(supplied_password,str) or not supplied_password:raise ValueError('请输入车辆 SSH 密码')
    if not ipaddress.ip_address(address).is_private or ipaddress.ip_address(address).is_loopback:raise ValueError('需要小车局域网IP')
    with MUTEX:
     vehicles.save_host(address)
     if address!=settings['host']:password=''
     connection_generation+=1;settings.update(host=address,monitor=bool(d.get('monitor',True)));atomic(DATA/'settings.json',settings)
     password=supplied_password
     STATE.update(online=False,vehicle=None,error=None)
    # Connect always performs one read, even when periodic monitoring is off.
    WAKE.set();threading.Thread(target=sync_once,daemon=True).start();return self.send(200,dict(queued=True,immediate_sync=True))
   if path=='/api/sync':WAKE.set();threading.Thread(target=sync_once,daemon=True).start();return self.send(200,dict(queued=True))
   if path=='/api/version':
    with MUTEX:v=save_version(d['name'],d['values'],d.get('note',''))
    return self.send(200,v)
   if path=='/api/deploy':
    with MUTEX:
     v=next((v for v in versions() if v['id']==d['id']),None)
     if not v:raise ValueError('请先保存参数版本')
     info=STATE.get('vehicle')
     if not info or not STATE['online'] or not info['hook_installed']:raise ValueError('车端未连接或未安装工作台接口')
     if d['mode'] not in ('next_run','stationary'):raise ValueError('无效应用方式')
     host=settings['host'];pw=password;release=info['release'];gen=connection_generation
    request=dict(schema=1,id=v['id'],hash=v['hash'],values=v['values'],mode=d['mode'],created=time.time())
    reply=remote.call(host,pw,remote.deploy_source(request,release))
    with (DATA/'deployments.jsonl').open('a',encoding='utf-8') as f:f.write(json.dumps(dict(at=time.time(),host=host,version=v['id'],hash=v['hash'],mode=d['mode'],reply=reply),ensure_ascii=False)+'\n')
    WAKE.set();return self.send(200,reply)
   if path=='/api/annotate':
    folder=self.folder(d['id'])
    if d['validity'] not in ('unreviewed','autonomous','contact','intervention','invalid'):raise ValueError('无效标注')
    atomic(folder/'annotation.json',dict(validity=d['validity'],note=str(d.get('note',''))[:500],updated=time.time()));refresh_report(folder);refresh_comparisons();round_fit.save(DATA,round_fit.build(DATA));return self.send(200,dict(saved=True))
   self.send(404,dict(error='Not found'))
  except Exception as e:self.send(400,dict(error=str(e)[:800]))
if __name__=='__main__':
 server=ThreadingHTTPServer(('127.0.0.1',PORT),Handler);threading.Thread(target=monitor,daemon=True).start()
 print(f'Tuning workbench http://127.0.0.1:{PORT}/',flush=True)
 if '--open' in sys.argv:webbrowser.open(f'http://127.0.0.1:{PORT}/')
 server.serve_forever()
