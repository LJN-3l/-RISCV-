"""Offline package check: no SSH, vehicle connection or upload."""
from pathlib import Path
import hashlib,json,os,subprocess,sys,time,urllib.error,urllib.request

ROOT=Path(__file__).resolve().parent
MAP=ROOT/'outputs/fixed-stops-20261115/duoia-mapping'
sys.path.insert(0,str(ROOT))
import console

def check():
    import numpy,scipy,PIL
    from scipy.spatial import cKDTree
    assert cKDTree([[0.,0.]]).query([0.,0.])[0]==0
    manifest=ROOT/'程序文件校验.json'
    if manifest.exists():
        for rel,expected in json.loads(manifest.read_text(encoding='utf-8')).items():
            p=ROOT/rel
            assert p.is_file() and hashlib.sha256(p.read_bytes()).hexdigest()==expected,'文件缺失或变化: '+rel
    for rel in ('console.py','verify.py','outputs/tuning-workbench-20261108/server.py',
                'outputs/fixed-stops-20261115/duoia-mapping/mapping_ide.py',
                'outputs/fixed-stops-20261115/duoia-mapping/manual_turn_editor.py',
                'outputs/fixed-stops-20261115/duoia-mapping/planner/national_workflow.py'):
        p=ROOT/rel;compile(p.read_text(encoding='utf-8-sig'),str(p),'exec')
    print('运行环境、核心文件和校验通过。',flush=True)
    # Separate ports keep the check independent of the user's normal UI.
    offset=1000
    console.start(offset,False)
    checks=[]
    try:
        for vehicle,app,port,_ in console.definitions(offset):
            profile=console.fetch(port,'/api/vehicle-profile')
            assert profile['id']==vehicle
            assert isinstance(profile['serial'],str)
            with console.OPEN.open(f'http://127.0.0.1:{port}/',timeout=20) as r:
                page=r.read();assert b'vehicle-profile.js' in page
            with console.OPEN.open(f'http://127.0.0.1:{port}/vehicle-profile.js',timeout=10) as r:assert r.read()
            if app=='mapping':
                status=console.fetch(port,'/api/remote/status');assert not status['busy']
                console.fetch(port,'/api/template')
                for asset in ('/mapping_remote.js','/manual-turn-editor.js'):
                    with console.OPEN.open(f'http://127.0.0.1:{port}{asset}',timeout=10) as r:assert r.read()
                previews=[]
                if status.get('map_preview'):previews.append(status['map_preview']['url'])
                for candidate in (status.get('routes') or {}).get('candidates',[]):
                    if candidate.get('available'):previews.extend([candidate['preview_url'],candidate['detail_url']])
                for asset in previews:
                    local=MAP/asset.lstrip('/')
                    if local.is_file():
                        with console.OPEN.open(f'http://127.0.0.1:{port}{asset}',timeout=10) as r:assert r.read()
            else:
                data=console.fetch(port,'/api/bootstrap')
                assert data['token'] and data['schema'] and not data['state']['online']
            # A request without the origin/token must be refused, without mutation.
            try:console.fetch(port,'/api/shutdown',{})
            except urllib.error.HTTPError as e:assert e.code==403
            else:raise AssertionError('Missing local request protection')
            checks.append(vehicle+'/'+app)
            print('通过: '+checks[-1],flush=True)
    finally:
        console.stop(offset)
    for _,_,port,_ in console.definitions(offset):
        for attempt in range(30):
            try:console.fetch(port,'/health')
            except urllib.error.HTTPError:time.sleep(.1)
            except OSError:break
            else:time.sleep(.1)
        else:raise AssertionError('服务未关闭: '+str(port))
    report=dict(ok=True,root=str(ROOT),python=sys.version,checks=checks,vehicle_connected=False,
                note='验证电脑运行环境、四个页面、历史地图路线预览与关闭流程；不发车。')
    (ROOT/'运行日志/离线检查结果.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    print('离线检查全部通过。请使用 01-启动双车控制台.cmd。',flush=True)

if __name__=='__main__':
    try:check()
    except Exception as exc:
        print('检查失败: '+str(exc),flush=True)
        raise
