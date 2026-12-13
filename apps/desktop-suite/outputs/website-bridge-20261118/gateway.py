"""Authenticated loopback-only reverse proxy for the two existing IDEs.

No vehicle commands are emitted on startup. Never refresh/retry a remote key
packet, and never relax the original mapping KeyLease deadlines.
"""
from pathlib import Path
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit, unquote
import http.client, json, os, re, secrets

HERE=Path(__file__).resolve().parent
PORT=8774
APPS={'mapping':8772,'tuning':8770,'mapping/vehicles/backup':8782,'tuning/vehicles/backup':8780}
TUNING_GET={'/','/app.js','/style.css','/parameter-guide.js','/round-fit-ui.js','/test-presets.js','/api/bootstrap','/api/state','/api/recommendation','/api/run','/api/export','/health'}
TUNING_POST={'/api/vehicle-parameters','/api/test-presets','/api/apply-recommendation','/api/connect','/api/sync','/api/version','/api/deploy','/api/annotate'}
MAPPING_GET={'/','/standard_workbench.html','/mapping_remote.js','/reference/standard-pdf.jpg','/api/template','/api/template/history','/api/remote/status','/api/latest'}
MAPPING_POST={'/api/template','/api/remote/start','/api/remote/keys','/api/remote/stop','/api/remote/plan','/api/remote/upload'}

TUNING_GET.update({'/vehicle-profile.js','/api/vehicle-profile'})
MAPPING_GET.update({'/vehicle-profile.js','/api/vehicle-profile'})
TUNING_POST.add('/api/vehicle-address')
MAPPING_POST.add('/api/vehicle-address')

def route(path,method):
    parsed=urlsplit(path)
    if parsed.scheme or parsed.netloc:return None
    decoded=unquote(parsed.path)
    if '%' in decoded or '\\' in decoded or any(p in ('.','..') for p in decoded.split('/')):return None
    match=re.fullmatch(r'/duoia/(mapping|tuning)(/.*)',decoded)
    if not match:return None
    app,local=match.groups();base_app=app
    if local.startswith('/vehicles/backup/'):
        app+='/vehicles/backup';local=local[len('/vehicles/backup'):]
    allowed=(TUNING_POST if base_app=='tuning' else MAPPING_POST) if method=='POST' else (TUNING_GET if base_app=='tuning' else MAPPING_GET)
    report=base_app=='mapping' and method in ('GET','HEAD') and re.fullmatch(r'/planner/packages/[a-zA-Z0-9_-]+/(standard-match\.(html|png)|route-preview\.png)',local)
    if local not in allowed and not report:return None
    return app,local+('?' + parsed.query if parsed.query else '')

def rewrite(app,path,kind,blob):
    prefix='/duoia/'+app
    base_app=app.split('/')[0]
    if kind.startswith(('text/html','text/javascript','application/javascript')):
        text=blob.decode('utf-8')
        # Existing API literals (including exports/beacon) stay within this IDE.
        text=re.sub(r'''(["'])/api/''',lambda m:m[1]+prefix+'/api/',text)
        if kind.startswith('text/html'):
            text=re.sub(r'''((?:src|href)=["'])/(?!/)''',lambda m:m[1]+prefix+'/',text)
            if path.split('?')[0] in ('/','/standard_workbench.html'):
                nav='<nav style="padding:10px 20px;background:#173247;color:white;font:14px system-ui"><a style="color:white" href="/duoia/">← 小车工作台</a> · '+('建图 IDE' if base_app=='mapping' else '调参工作台')+' · 公网连接</nav>'
                text=re.sub(r'(<body[^>]*>)',lambda m:m[1]+nav,text,count=1)
        return text.encode('utf-8')
    if kind.startswith('application/json') and base_app=='mapping' and path=='/api/latest':
        data=json.loads(blob)
        if data.get('url','') and data['url'].startswith('/planner/packages/'):data['url']=prefix+data['url']
        return json.dumps(data,ensure_ascii=False).encode()
    if kind.startswith('application/json') and base_app=='mapping' and path=='/api/remote/status':
        data=json.loads(blob)
        if data.get('map_preview'):data['map_preview']['url']=prefix+data['map_preview']['url']
        for candidate in (data.get('routes') or {}).get('candidates',[]):
            for key in ('preview_url','detail_url'):
                if candidate.get(key,'').startswith('/planner/packages/'):candidate[key]=prefix+candidate[key]
        return json.dumps(data,ensure_ascii=False).encode()
    return blob

class Handler(BaseHTTPRequestHandler):
    def log_message(self,*args):pass
    def respond(self,status,body,kind='application/json; charset=utf-8',extra=None):
        self.send_response(status)
        for k,v in {'Content-Type':kind,'Content-Length':str(len(body)),'Cache-Control':'private, no-store','X-Duoia-Gateway':'1','X-Content-Type-Options':'nosniff',**(extra or {})}.items():self.send_header(k,v)
        self.end_headers()
        if self.command!='HEAD':
            try:self.wfile.write(body)
            except (BrokenPipeError,ConnectionResetError):pass
    def handle_proxy(self):
        expected=self.server.bridge_key
        if not expected or not secrets.compare_digest(self.headers.get('X-Duoia-Bridge-Key',''),expected):
            self.respond(401,b'{"error":"Unauthorized"}');return
        if self.path=='/duoia/bridge/health' and self.command=='GET':self.respond(200,b'{"ok":true}');return
        target=route(self.path,self.command)
        if not target:self.respond(404,b'{"error":"Not found"}');return
        app,path=target;port=APPS[app]
        try:
            size=int(self.headers.get('Content-Length','0'))
            if self.headers.get('Transfer-Encoding') or size<0 or size>20000:
                self.respond(413,b'{"error":"Request too large"}');return
            self.connection.settimeout(10)
            body=self.rfile.read(size) if size else None
            headers={'Host':f'127.0.0.1:{port}','Origin':f'http://127.0.0.1:{port}','Accept-Encoding':'identity'}
            for k in ('Content-Type','X-Workbench-Token','Accept'):
                if self.headers.get(k):headers[k]=self.headers[k]
            conn=http.client.HTTPConnection('127.0.0.1',port,timeout=85)
            try:
                # A HEAD is executed as a read-only GET to avoid inherited
                # SimpleHTTPRequestHandler filesystem handling on mapping APIs.
                conn.request('GET' if self.command=='HEAD' else self.command,path,body,headers)
                res=conn.getresponse();blob=res.read();kind=res.getheader('Content-Type','application/octet-stream')
                blob=rewrite(app,path,kind,blob)
                extra={'Content-Disposition':res.getheader('Content-Disposition')} if res.getheader('Content-Disposition') else None
                self.respond(res.status,blob,kind,extra)
            finally:conn.close()
        except (OSError,ValueError,http.client.HTTPException):
            self.respond(503,json.dumps({'error':'电脑端 IDE 暂时不可用，请检查本机连接程序。'},ensure_ascii=False).encode())
    do_GET=handle_proxy
    do_POST=handle_proxy
    do_HEAD=handle_proxy

def serve(key,port=PORT):
    server=ThreadingHTTPServer(('127.0.0.1',port),Handler);server.daemon_threads=True;server.bridge_key=key
    return server

if __name__=='__main__':
    key=json.loads((HERE/'.private/config.json').read_text(encoding='utf-8'))['bridge_key']
    serve(key).serve_forever()
