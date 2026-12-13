"""Browser mapping bridge, reusing the existing vehicle desktop-input protocol.

Browser key leases retain the original vehicle echo. A server timer cannot
refresh a stale key packet. No navigation execution endpoint exists here.
"""
import json,math,os,sys,time,threading,subprocess,tempfile,ipaddress,secrets,base64,io,hashlib
from PIL import Image
from pathlib import Path
from collections import deque
ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT.parents[1]/'vehicle-console-20261128'))
import vehicle_profiles as vehicles
DATA=Path(os.environ.get('DUOIA_MAPPING_DATA',str(ROOT if vehicles.PROFILE['id']=='main' else ROOT/'profiles/backup')))
os.environ['DUOIA_MAPPING_DATA']=str(DATA)
os.environ['DUOIA_EXPECTED_SERIAL']=vehicles.PROFILE['serial']
sys.path.insert(0,str(ROOT/'transport'));sys.path.insert(0,str(ROOT/'planner'))
from duoia_vehicle_ssh import run,check_result
from mapping_pipeline import snapshot,new_map_ready

class KeyLease:
    def __init__(self):
        self.seq=-1;self.keys='';self.echo=None;self.received=-math.inf;self.armed=False
    def accept(self,packet,now,vehicle_tick,ready):
        seq=packet.get('seq');echo=packet.get('echo');keys=packet.get('keys','')
        if not isinstance(seq,int) or isinstance(seq,bool) or seq<=self.seq:return False
        if not isinstance(echo,(int,float)) or not math.isfinite(echo) or vehicle_tick is None or not 0<=vehicle_tick-echo<=.2:return False
        if not isinstance(keys,str) or set(keys)-set('wsadqex'):return False
        # A resumed page or stalled browser must first send all keys released.
        if now-self.received>.15:self.armed=False
        self.seq=seq;self.echo=echo;self.received=now
        focused=packet.get('focused') is True
        if not ready or not focused:self.armed=False
        elif not keys:self.armed=True
        self.keys=keys if ready and focused and self.armed else ''
        return True
    def output(self,now,ready):
        if not ready or now-self.received>.15:
            self.armed=False;return ''
        return self.keys

class MappingIDE:
    def __init__(self):
        self.lock=threading.RLock();self.phase='IDLE';self.logs=deque(maxlen=250)
        self.process=None;self.token=None;self.telemetry={};self.telemetry_at=0
        self.lease=KeyLease();self.secret=None;self.quitting=False;self.host=None;self.password=None
        self.auto_plan=False;self.browser_at=0;self.before=None;self.saved_token=None;self.error=None
        try:self.map_preview=json.loads((DATA/'planner/map-preview.json').read_text(encoding='utf-8'))
        except (OSError,ValueError):self.map_preview=None
    def preview_map(self,blob,token):
        sha=hashlib.sha256(blob).hexdigest()
        if sha!=token['sha256']['map.pgm']:raise ValueError('地图预览校验失败')
        folder=DATA/'planner/packages'/('map-'+sha);folder.mkdir(parents=True,exist_ok=True)
        Image.open(io.BytesIO(blob)).save(folder/'route-preview.png')
        preview=dict(name=Path(token['directory']).name,url='/planner/packages/'+folder.name+'/route-preview.png')
        (DATA/'planner/map-preview.json').write_text(json.dumps(preview),encoding='utf-8')
        with self.lock:self.map_preview=preview
    def log(self,line):
        with self.lock:self.logs.append(str(line))
    def credentials(self,data):
        host=str(ipaddress.IPv4Address(data['host']));password=data.get('password','')
        vehicles.require_connection_config()
        if not isinstance(password,str) or not password:raise ValueError('请输入车辆 SSH 密码')
        if not ipaddress.ip_address(host).is_private or ipaddress.ip_address(host).is_loopback:raise ValueError('请填写小车局域网IP')
        vehicles.check_host(host)
        vehicles.save_host(host)
        self.host=host;self.password=password
        os.environ.update(DUOIA_HOST=host,DUOIA_SSH_PASSWORD=password,DUOIA_SSH_USERNAME=vehicles.SSH_USERNAME,DUOIA_SSH_HOSTKEY=vehicles.SSH_HOSTKEY,DUOIA_PLINK=str(ROOT/'tools/plink.exe'),PYTHONUTF8='1')
    def busy(self):return self.phase in ('CONNECTING','MAPPING','SAVING','PLANNING','UPLOADING') or (self.process is not None and self.process.poll() is None)
    def candidates(self):
        try:
            value=json.loads((DATA/'planner/national-candidates.json').read_text(encoding='utf-8'))
            return value if value['vehicle']==vehicles.PROFILE['id'] else None
        except (OSError,ValueError,KeyError):return None
    def invalidate_candidates(self):
        (DATA/'planner/national-candidates.json').unlink(missing_ok=True)
    def start(self,data):
        with self.lock:
            if self.busy():raise ValueError('已有建图或规划任务，请先结束当前任务')
            self.credentials(data);self.phase='CONNECTING';self.error=None;self.logs.clear();self.telemetry={}
            self.map_preview=None;(DATA/'planner/map-preview.json').unlink(missing_ok=True)
            self.invalidate_candidates()
            self.token=secrets.token_urlsafe(24);self.lease=KeyLease();self.quitting=False;self.saved_token=None
            self.auto_plan=data.get('auto_plan') is True;self.browser_at=time.monotonic()
            threading.Thread(target=self._mapping,daemon=True).start()
            return dict(session=self.token,phase=self.phase)
    def keys(self,data):
        with self.lock:
            if data.get('session')!=self.token or not self.token:raise ValueError('遥控会话已失效')
            self.browser_at=time.monotonic()
            if self.phase not in ('CONNECTING','MAPPING'):return {'accepted':False,'phase':self.phase}
            fresh=time.monotonic()-self.telemetry_at<.2
            ok=self.lease.accept(data,time.monotonic(),self.telemetry.get('tick'),fresh and bool(self.telemetry.get('ready')))
            return dict(accepted=ok,telemetry=self.telemetry,telemetry_fresh=fresh,phase=self.phase)
    def stop(self,data=None):
        with self.lock:
            if data is not None and data.get('session')!=self.token:raise ValueError('遥控会话已失效')
            if self.phase in ('CONNECTING','MAPPING'):
                self.quitting=True;self.lease.keys='';self.lease.armed=False;self.phase='SAVING'
            return dict(phase=self.phase)
    def _mapping(self):
        secret=None;proc=None
        try:
            # Read only before launch; never kill another driver or navigation.
            check=run("import subprocess,json; q=subprocess.run(['fuser','/dev/car'],capture_output=True); print(json.dumps(dict(idle=q.returncode==1)))",timeout=15)
            check_result(check)
            if not json.loads(check.stdout)['idle']:raise RuntimeError('电机串口已被占用，请结束现有遥控或导航')
            self.before=snapshot()['token']
            if self.quitting:raise RuntimeError('连接已取消，未启动遥控')
            with tempfile.NamedTemporaryFile(mode='w',delete=False,encoding='utf-8') as fh:
                secret=Path(fh.name);fh.write(self.password)
            cmd=[str(ROOT/'tools/plink.exe'),'-ssh','-T','-batch','-no-antispoof','-hostkey',
                 vehicles.SSH_HOSTKEY,'-pwfile',str(secret),vehicles.SSH_USERNAME+'@'+self.host,
                 vehicles.PROFILE['mapping_command']]
            proc=subprocess.Popen(cmd,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
            with self.lock:self.process=proc;self.phase='MAPPING' if not self.quitting else 'SAVING'
            def read():
                for raw in iter(proc.stdout.readline,b''):
                    text=raw.decode('utf-8',errors='replace').rstrip()
                    try:row=json.loads(text)
                    except ValueError:row=None
                    if isinstance(row,dict) and row.get('type')=='control':
                        with self.lock:self.telemetry=row;self.telemetry_at=time.monotonic()
                    else:self.log(text)
            reader=threading.Thread(target=read,daemon=True);reader.start();sequence=0
            while proc.poll() is None:
                now=time.monotonic()
                with self.lock:
                    if now-self.browser_at>5:self.quitting=True;self.phase='SAVING';self.log('页面失联超过5秒：松键并保存退出')
                    ready=bool(self.telemetry.get('ready')) and now-self.telemetry_at<.2
                    keys=self.lease.output(now,ready);echo=self.lease.echo
                    quit_now=self.quitting
                    if quit_now:keys='x';echo=self.telemetry.get('tick')
                    sequence+=1
                if echo is not None:
                    proc.stdin.write((json.dumps(dict(seq=sequence,echo=echo,keys=keys,quit=quit_now))+'\n').encode());proc.stdin.flush()
                if quit_now:
                    proc.stdin.close();break
                time.sleep(.025)
            try:proc.wait(timeout=45)
            except subprocess.TimeoutExpired:proc.kill();proc.wait();raise RuntimeError('建图保存超时，请检查车端保存状态')
            reader.join(timeout=2)
            current=snapshot(include_map=True)
            if not new_map_ready(self.before,current):raise RuntimeError('没有新的完整地图；不会用旧图自动规划')
            try:self.preview_map(base64.b64decode(current['map_pgm']),current['token'])
            except Exception as exc:self.log('地图已保存，预览读取失败：'+str(exc))
            with self.lock:
                self.saved_token=current['token'];self.phase='SAVED';self.log('地图保存已验证，可以规划。')
                if self.auto_plan:self.prepare()
        except Exception as exc:
            with self.lock:self.phase='ERROR';self.error=str(exc);self.log(self.error)
        finally:
            if proc is not None and proc.poll() is None:
                try:proc.stdin.close();proc.wait(timeout=45)
                except Exception:proc.kill()
            if secret:secret.unlink(missing_ok=True)
    def prepare(self,data=None):
        with self.lock:
            if self.busy():raise ValueError('先完成建图保存，再开始规划')
            if data is not None:self.credentials(data)
            if not self.host or not self.password:raise ValueError('需要车辆连接信息')
            self.phase='PLANNING';self.error=None
            self.invalidate_candidates()
            threading.Thread(target=self._prepare,daemon=True).start()
            return dict(phase=self.phase)
    def upload(self,data):
        with self.lock:
            if self.busy():raise ValueError('请等待当前任务完成')
            identifier=data.get('candidate_id');index=self.candidates()
            if not index or not any(c.get('available') and c.get('id')==identifier for c in index['candidates']):
                raise ValueError('请选择本次生成的可用路线')
            self.credentials(data);self.phase='UPLOADING';self.error=None
            threading.Thread(target=self._prepare,args=('upload',identifier),daemon=True).start()
            return dict(phase=self.phase)
    def _prepare(self,action='plan',identifier=None):
        try:
            args=[sys.executable,str(ROOT/'planner/national_workflow.py'),action]
            if identifier:args+=['--candidate-id',identifier]
            if action=='plan' and self.saved_token:
                receipt=DATA/'planner/ide_expected_map.json';receipt.parent.mkdir(parents=True,exist_ok=True);receipt.write_text(json.dumps(self.saved_token),encoding='utf-8')
                args+=['--expected-token',str(receipt)]
            env=os.environ.copy();env['DUOIA_NO_BROWSER']='1'
            proc=subprocess.Popen(args,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,env=env,creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
            for line in iter(proc.stdout.readline,b''):self.log(line.decode('utf-8',errors='replace').rstrip())
            if proc.wait()!=0:raise RuntimeError('规划失败' if action=='plan' else '上传失败；车端原路线已保留，请查看日志')
            with self.lock:
                self.phase='CANDIDATES' if action=='plan' else 'READY'
                self.log('请选择上绕或下绕路线，再点击上传。' if action=='plan' else '所选路线上传完成；行驶调参保持不变，未发车。')
        except Exception as e:self.phase='ERROR';self.error=str(e);self.log(e)
    def status(self):
        with self.lock:
            return dict(phase=self.phase,host=self.host,vehicle_profile=vehicles.PROFILE['id'],console_root=os.environ.get('DUOIA_CONSOLE_ROOT',''),busy=self.busy(),telemetry=self.telemetry,
                telemetry_fresh=time.monotonic()-self.telemetry_at<.2,logs=list(self.logs),error=self.error,
                mapping_saved=self.saved_token is not None,routes=self.candidates(),map_preview=self.map_preview)
