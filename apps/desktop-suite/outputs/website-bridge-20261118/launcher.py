"""Run the local IDEs and an authenticated outbound website connection."""
from pathlib import Path
import json, os, re, socket, subprocess, sys, threading, time, urllib.request, urllib.error
sys.path.insert(0,str(Path(__file__).resolve().parent))
from gateway import serve, PORT

HERE=Path(__file__).resolve().parent
ROOT=HERE.parent.parent
FLAGS=getattr(subprocess,'CREATE_NO_WINDOW',0)

def fetch(url,data=None,headers=None,timeout=12):
    req=urllib.request.Request(url,data=data,headers={'User-Agent':'Mozilla/5.0 DUOIA-Bridge/1.0',**(headers or {})})
    # Local connections must never pass through a configured HTTP proxy.
    opener=urllib.request.build_opener(urllib.request.ProxyHandler({})) if url.startswith('http://127.0.0.1:') else urllib.request.build_opener()
    with opener.open(req,timeout=timeout) as r:return r.read()

def start_ide(app,port,script,interpreter,vehicle='main'):
    probe='/health' if app=='tuning' else '/api/remote/status'
    try:
        data=json.loads(fetch(f'http://127.0.0.1:{port}'+probe,timeout=2))
        if (app=='tuning' and data.get('ok') and data.get('vehicle_profile')==vehicle) or (app=='mapping' and 'phase' in data and data.get('vehicle_profile')==vehicle):return
    except Exception:pass
    if app=='mapping':
        code="import runpy,webbrowser;webbrowser.open=lambda *a,**k:False;runpy.run_path("+repr(str(script))+",run_name='__main__')"
        cmd=[str(interpreter),'-X','utf8','-c',code]
    else:cmd=[str(interpreter),'-X','utf8',str(script)]
    env=dict(os.environ,PYTHONUTF8='1',DUOIA_VEHICLE=vehicle,TUNING_PORT=str(port),MAPPING_PORT=str(port))
    for key in ('DUOIA_SSH_PASSWORD','DUOIA_HOST','TUNING_DATA_DIR','DUOIA_MAPPING_DATA','DUOIA_EXPECTED_SERIAL'):
        env.pop(key,None)
    if vehicle=='backup' and app=='mapping':env['DUOIA_MAPPING_DATA']=str(script.parent/'profiles/backup')
    with (HERE/(app+'-'+vehicle+'.log')).open('ab') as log:
        proc=subprocess.Popen(cmd,cwd=script.parent,stdout=log,stderr=log,creationflags=FLAGS,env=env)
    for _ in range(40):
        if proc.poll() is not None:raise RuntimeError(app+'启动失败，请查看'+app+'-'+vehicle+'.log')
        try:
            data=json.loads(fetch(f'http://127.0.0.1:{port}'+probe,timeout=1))
            if (app=='tuning' and data.get('ok') and data.get('vehicle_profile')==vehicle) or (app=='mapping' and 'phase' in data and data.get('vehicle_profile')==vehicle):return
        except Exception:time.sleep(.25)
    raise RuntimeError(app+'启动超时')

def start_consoles():
    mapping=ROOT/'outputs/fixed-stops-20261115/duoia-mapping'
    interpreter=mapping/'runtime/python.exe'
    for vehicle,mp,tp in [('main',8772,8770),('backup',8782,8780)]:
        start_ide('mapping',mp,mapping/'standard_workbench.py',interpreter,vehicle)
        start_ide('tuning',tp,ROOT/'outputs/tuning-workbench-20261108/server.py',interpreter,vehicle)

def main():
    if '--local' in sys.argv:
        start_consoles()
        if '--no-browser' not in sys.argv:
            import webbrowser
            webbrowser.open('http://127.0.0.1:'+('8770' if '--tuning' in sys.argv else '8772')+'/')
        print('主力车 / 备用车控制台已就绪。',flush=True)
        return
    config=json.loads((HERE/'.private/config.json').read_text(encoding='utf-8'))
    # Bind before starting anything: second click simply reuses the connection.
    try:server=serve(config['bridge_key'])
    except OSError:
        try:
            d=json.loads(fetch(f'http://127.0.0.1:{PORT}/duoia/bridge/health',headers={'X-Duoia-Bridge-Key':config['bridge_key']}))
            if d.get('ok'):print('网站连接程序已在运行：'+config['site']+'/duoia/',flush=True);return
        except Exception:pass
        raise RuntimeError('8774端口被其他程序占用')
    start_consoles()
    threading.Thread(target=server.serve_forever,daemon=True).start()
    print('两个 IDE 已就绪；正在连接网站。关闭本窗口会断开网站连接，本地 IDE 保留。',flush=True)
    tunnel=None
    try:
        while True:
            logpath=HERE/'tunnel.log'
            with logpath.open('wb') as log:
                tunnel=subprocess.Popen([str(HERE/'tools/cloudflared.exe'),'tunnel','--url',f'http://127.0.0.1:{PORT}','--protocol','http2','--edge-ip-version','4','--no-autoupdate'],stdout=log,stderr=log,creationflags=FLAGS)
            origin=None
            for _ in range(120):
                if tunnel.poll() is not None:break
                text=logpath.read_text(encoding='utf-8',errors='replace')
                found=re.search(r'https://[a-z0-9-]+\.trycloudflare\.com',text)
                if found:origin=found[0];break
                time.sleep(1)
            if not origin:
                if tunnel.poll() is None:tunnel.terminate();tunnel.wait(timeout=10)
                print('网络隧道暂未连通，15秒后重试。',flush=True);time.sleep(15);continue
            while tunnel.poll() is None:
                try:
                    # Check loopback locally; the website probes the public
                    # tunnel itself. This works even if local DNS filters the
                    # temporary hostname. Heartbeat expires in 90 seconds.
                    d=json.loads(fetch(f'http://127.0.0.1:{PORT}/duoia/bridge/health',headers={'X-Duoia-Bridge-Key':config['bridge_key']}))
                    if not d.get('ok'):raise RuntimeError('Gateway unavailable')
                    fetch(config['site']+'/duoia/bridge/register',json.dumps({'origin':origin}).encode(),{'Authorization':'Bearer '+config['bridge_key'],'Content-Type':'application/json'})
                    (HERE/'status.json').write_text(json.dumps({'online_at':time.time(),'site':config['site']+'/duoia/','pid':os.getpid()}),encoding='utf-8')
                    print('已连接 '+config['site']+'/duoia/',flush=True)
                except Exception as exc:print('连接待恢复：'+type(exc).__name__,flush=True)
                time.sleep(25)
    except KeyboardInterrupt:print('网站连接已关闭。',flush=True)
    finally:
        server.shutdown();server.server_close()
        if tunnel is not None and tunnel.poll() is None:tunnel.terminate();tunnel.wait(timeout=10)

if __name__=='__main__':main()
