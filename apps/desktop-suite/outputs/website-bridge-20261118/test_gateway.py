import unittest,threading,urllib.request,urllib.error,http.server,json
import gateway
class Tests(unittest.TestCase):
 def test_whitelist(self):
  for p in ['/duoia/mapping/settings.json','/duoia/mapping/mapping_ide.py','/duoia/mapping/tools/plink.exe','/duoia/mapping/planner/packages/x/manifest.json','/duoia/mapping/%2e%2e/settings.json','/duoia/mapping/%252e%252e/settings.json','/duoia/tuning/data/settings.json','https://evil.com/duoia/tuning/']:
   self.assertIsNone(gateway.route(p,'GET'),p)
  self.assertEqual(gateway.route('/duoia/mapping/planner/packages/vehicle-123/standard-match.png','GET'),('mapping','/planner/packages/vehicle-123/standard-match.png'))
 def test_rewrite(self):
  s=gateway.rewrite('tuning','/','text/html',b'<body><script src="/app.js"></script>fetch(\'/api/state\');location.href=\'/api/export?id=x\'</body>')
  self.assertIn(b'/duoia/tuning/app.js',s);self.assertIn(b'/duoia/tuning/api/export',s);self.assertIn(b'/duoia/tuning/api/state',s)
  r=json.loads(gateway.rewrite('mapping','/api/latest','application/json',b'{"url":"/planner/packages/a/standard-match.html"}'))
  self.assertEqual(r['url'],'/duoia/mapping/planner/packages/a/standard-match.html')
 def test_auth_and_forwarding(self):
  calls=[]
  class Upstream(http.server.BaseHTTPRequestHandler):
   def do_POST(self):
    calls.append((self.path,dict(self.headers),self.rfile.read(int(self.headers['Content-Length']))));self.send_response(200);self.send_header('Content-Type','application/json');self.end_headers();self.wfile.write(b'{"accepted":true}')
   def log_message(self,*args):pass
  up=http.server.ThreadingHTTPServer(('127.0.0.1',0),Upstream);original=gateway.APPS['mapping'];gateway.APPS['mapping']=up.server_port
  server=gateway.serve('test-key',0)
  for s in [up,server]:threading.Thread(target=s.serve_forever,daemon=True).start()
  url=f'http://127.0.0.1:{server.server_port}/duoia/mapping/api/remote/keys'
  try:
   with self.assertRaises(urllib.error.HTTPError) as e:urllib.request.urlopen(urllib.request.Request(url,data=b'{}'))
   self.assertEqual(e.exception.code,401);self.assertEqual(calls,[])
   data=b'{"seq":7,"echo":123,"keys":"","focused":false}'
   req=urllib.request.Request(url,data=data,headers={'X-Duoia-Bridge-Key':'test-key','Content-Type':'application/json'})
   self.assertTrue(json.load(urllib.request.urlopen(req))['accepted']);self.assertEqual(len(calls),1);self.assertEqual(calls[0][2],data);self.assertEqual(calls[0][1]['Origin'],f'http://127.0.0.1:{up.server_port}');self.assertNotIn('X-Duoia-Bridge-Key',calls[0][1])
  finally:
   gateway.APPS['mapping']=original
   for s in [server,up]:s.shutdown();s.server_close()
if __name__=='__main__':unittest.main()
