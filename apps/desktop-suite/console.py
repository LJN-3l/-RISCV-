"""Portable team launcher. Starts localhost UI only; never starts a vehicle."""
from pathlib import Path
import argparse,json,os,subprocess,sys,time,urllib.request,urllib.error,webbrowser
ROOT=Path(__file__).resolve().parent
MAP=ROOT/'outputs/fixed-stops-20261115/duoia-mapping'
TUNE=ROOT/'outputs/tuning-workbench-20261108'
PY=MAP/'runtime/python.exe'
LOGS=ROOT/'运行日志';LOGS.mkdir(exist_ok=True)
OPEN=urllib.request.build_opener(urllib.request.ProxyHandler({}))

def fetch(port,path,body=None,headers=None):
    req=urllib.request.Request(f'http://127.0.0.1:{port}{path}',data=json.dumps(body).encode() if body is not None else None,headers={'Content-Type':'application/json',**(headers or {})})
    with OPEN.open(req,timeout=60 if path=='/api/bootstrap' else 4) as r:return json.load(r)

def definitions(offset=0):
    return [(vehicle,app,port+offset,MAP/'standard_workbench.py' if app=='mapping' else TUNE/'server.py')
            for vehicle,mp,tp in [('main',8772,8770),('backup',8782,8780)] for app,port in [('mapping',mp),('tuning',tp)]]

def inspect(app,port):return fetch(port,'/api/remote/status' if app=='mapping' else '/health')
def ours(info,vehicle):return info.get('vehicle_profile')==vehicle and info.get('console_root')==str(ROOT)

def start(offset=0,show=True):
    items=definitions(offset)
    # Never silently reuse another checkout on the same port.
    for vehicle,app,port,script in items:
        try:info=inspect(app,port)
        except (OSError,ValueError):continue
        if not ours(info,vehicle):raise RuntimeError(f'{port}端口正在运行其他目录的控制台。请先关闭旧控制台，再启动本包。不会自动结束旧进程。')
    started=[]
    try:
        for vehicle,app,port,script in items:
            try:
                if ours(inspect(app,port),vehicle):continue
            except (OSError,ValueError):pass
            env=dict(os.environ,PYTHONUTF8='1',DUOIA_VEHICLE=vehicle,TUNING_PORT=str(port),MAPPING_PORT=str(port),DUOIA_CONSOLE_ROOT=str(ROOT))
            for key in ('DUOIA_HOST','DUOIA_EXPECTED_SERIAL','DUOIA_MAPPING_DATA','TUNING_DATA_DIR','DUOIA_SSH_PASSWORD'):env.pop(key,None)
            if app=='mapping' and vehicle=='backup':env['DUOIA_MAPPING_DATA']=str(MAP/'profiles/backup')
            code="import runpy,webbrowser;webbrowser.open=lambda *a,**k:False;runpy.run_path("+repr(str(script))+",run_name='__main__')"
            with (LOGS/(vehicle+'-'+app+'.log')).open('ab') as log:
                proc=subprocess.Popen([str(PY),'-X','utf8','-c',code],cwd=script.parent,env=env,stdout=log,stderr=log,creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
            started.append(proc)
            for _ in range(80):
                if proc.poll() is not None:raise RuntimeError(f'{vehicle}/{app}启动失败，请查看运行日志。')
                try:
                    if ours(inspect(app,port),vehicle):break
                except (OSError,ValueError):pass
                time.sleep(.25)
            else:raise RuntimeError(f'{vehicle}/{app}启动超时')
    except BaseException:
        for proc in started:
            if proc.poll() is None:proc.terminate()
        raise
    (LOGS/'services.json').write_text(json.dumps(dict(root=str(ROOT),ports=[x[2] for x in items]),indent=2),encoding='utf-8')
    print('双车控制台已就绪；启动没有连接或驱动车辆。',flush=True)
    for vehicle,app,port,_ in items:print(vehicle,app,f'http://127.0.0.1:{port}/',flush=True)
    if show:webbrowser.open((ROOT/'控制台入口.html').as_uri())

def stop(offset=0):
    items=definitions(offset);owned=[]
    for vehicle,app,port,_ in items:
        try:info=inspect(app,port)
        except (OSError,ValueError):continue
        if not ours(info,vehicle):continue
        if app=='mapping' and info.get('busy'):raise RuntimeError('建图/规划/上传正在进行，请先在页面完成任务，再关闭后台。')
        owned.append((app,port))
    for app,port in owned:
        if app=='mapping':fetch(port,'/api/shutdown',{}, {'Origin':f'http://127.0.0.1:{port}'})
        else:
            token=fetch(port,'/api/bootstrap')['token'];fetch(port,'/api/shutdown',{}, {'X-Workbench-Token':token})
    print('已关闭本交接包的本地后台；没有操作车端导航。')

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('action',choices=['start','stop'],nargs='?',default='start');p.add_argument('--offset',type=int,default=0);p.add_argument('--no-browser',action='store_true');a=p.parse_args()
    try:stop(a.offset) if a.action=='stop' else start(a.offset,not a.no_browser)
    except Exception as e:print('启动/关闭失败：'+str(e));raise SystemExit(1)
