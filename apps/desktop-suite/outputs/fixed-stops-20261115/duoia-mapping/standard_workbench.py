"""Local mapping IDE: template editor and explicit held-key remote mapping."""
import json,sys,time,webbrowser,os,threading
from pathlib import Path
from http.server import ThreadingHTTPServer,SimpleHTTPRequestHandler
from urllib.parse import urlparse
ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT))
sys.path.insert(0,str(ROOT/'planner'))
sys.path.insert(0,str(ROOT.parents[1]/'vehicle-console-20261128'))
import vehicle_profiles as vehicles
DATA=Path(os.environ.get('DUOIA_MAPPING_DATA',str(ROOT if vehicles.PROFILE['id']=='main' else ROOT/'profiles/backup')))
DATA.mkdir(parents=True,exist_ok=True)
if not (DATA/'standard_track.json').exists():
    (DATA/'standard_track.json').write_bytes((ROOT/'standard_track.json').read_bytes())
os.environ['DUOIA_MAPPING_DATA']=str(DATA)
from standard_track import read_template
from mapping_ide import MappingIDE
from template_history import snapshots
PORT=int(os.environ.get('MAPPING_PORT',str(vehicles.PROFILE['mapping_port'])))
IDE=MappingIDE()
SERVER=None

class Handler(SimpleHTTPRequestHandler):
    def __init__(self,*args,**kw):super().__init__(*args,directory=str(ROOT),**kw)
    def end_headers(self):
        self.send_header('Cache-Control','no-store');super().end_headers()
    def do_GET(self):
        if self.path=='/api/vehicle-profile':self.reply(vehicles.public('mapping'));return
        if self.path=='/vehicle-profile.js':
            blob=vehicles.script();self.send_response(200);self.send_header('Content-Type','text/javascript; charset=utf-8');self.send_header('Content-Length',str(len(blob)));self.end_headers();self.wfile.write(blob);return
        if self.path in ('/','/standard_workbench.html'):
            blob=vehicles.html((ROOT/'standard_workbench.html').read_bytes());self.send_response(200);self.send_header('Content-Type','text/html; charset=utf-8');self.send_header('Content-Length',str(len(blob)));self.end_headers();self.wfile.write(blob);return
        if self.path=='/':self.path='/standard_workbench.html'
        if self.path=='/api/template':
            self.reply(read_template(DATA/'standard_track.json'));return
        if self.path=='/api/template/history':
            self.reply(snapshots(DATA));return
        if self.path=='/api/remote/status':
            self.reply(IDE.status());return
        if self.path=='/api/latest':
            latest=None
            receipt=DATA/'planner/latest-upload.json'
            if receipt.exists():
                name=json.loads(receipt.read_text(encoding='utf-8'))['package']
                selected=DATA/'planner/packages'/name/'standard-match.html'
                if Path(name).name==name and selected.is_file():latest=selected
            self.reply({'url':'/'+latest.relative_to(DATA).as_posix() if latest else None});return
        return super().do_GET()
    def translate_path(self,path):
        resolved=Path(super().translate_path(path))
        try:relative=resolved.relative_to(ROOT/'planner/packages')
        except ValueError:return str(resolved)
        return str(DATA/'planner/packages'/relative)
    def reply(self,data,code=200):
        payload=json.dumps(data,ensure_ascii=False).encode();self.send_response(code)
        self.send_header('Content-Type','application/json; charset=utf-8');self.send_header('Content-Length',str(len(payload)))
        self.send_header('Cache-Control','no-store');self.end_headers();self.wfile.write(payload)
    def do_POST(self):
        origin=self.headers.get('Origin','')
        if origin!=f'http://127.0.0.1:{PORT}':self.reply({'error':'Local editor origin required'},403);return
        temp=DATA/('standard_track.tmp-'+str(time.time_ns())+'.json')
        try:
            size=int(self.headers.get('Content-Length','0'))
            if not 0<size<20000:raise ValueError('Invalid request size')
            data=json.loads(self.rfile.read(size))
            if self.path=='/api/shutdown':
                if data:raise ValueError('关闭操作不接受参数')
                if IDE.busy():raise ValueError('建图/规划正在进行，请先完成当前任务')
                self.reply({'stopped':True})
                threading.Thread(target=SERVER.shutdown,daemon=True).start()
                return
            if self.path=='/api/manual-turns':
                from manual_turn_editor import action
                self.reply(action(IDE,vehicles.PROFILE,DATA,data));return
            if self.path=='/api/vehicle-address':
                with IDE.lock:
                    if IDE.busy():raise ValueError('建图或规划进行中，请结束后再保存地址')
                    reply=vehicles.save_host(data['host'])
                self.reply(reply);return
            actions={'/api/remote/start':IDE.start,'/api/remote/keys':IDE.keys,'/api/remote/stop':IDE.stop,'/api/remote/plan':IDE.prepare,'/api/remote/upload':IDE.upload}
            if self.path in actions:self.reply(actions[self.path](data));return
            if self.path!='/api/template':self.reply({'error':'Not found'},404);return
            if IDE.busy():raise ValueError('建图/规划进行中；完成后再保存模板，避免一轮使用两套参数')
            temp.write_text(json.dumps(data,ensure_ascii=False,indent=2),encoding='utf-8')
            read_template(temp)
            target=DATA/'standard_track.json';backup=DATA/'template_history';backup.mkdir(exist_ok=True)
            (backup/('standard-'+str(time.time_ns())+'.json')).write_bytes(target.read_bytes())
            with IDE.lock:
                if IDE.busy():raise ValueError('当前任务正在使用参数，请完成后保存')
                os.replace(temp,target);IDE.invalidate_candidates()
            self.reply({'saved':True,'message':'已保存参数。生成候选路线后，选择上绕或下绕再上传。未启动车辆。'})
        except (ValueError,KeyError,TypeError,RuntimeError) as e:self.reply({'error':str(e)},400)
        finally:temp.unlink(missing_ok=True)

if __name__=='__main__':
    url=f'http://127.0.0.1:{PORT}/'
    try:SERVER=ThreadingHTTPServer(('127.0.0.1',PORT),Handler)
    except OSError:
        print(f'Port {PORT} occupied. If this workbench is already open, reuse it.');raise SystemExit(1)
    webbrowser.open(url);print('Standard template editor: '+url+' (Ctrl+C stops server)')
    try:SERVER.serve_forever()
    except KeyboardInterrupt:IDE.stop()
