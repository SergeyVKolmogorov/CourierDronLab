"""Local browser UI; Python stdlib only, localhost and per-run CSRF token."""
import argparse
import json
import secrets
import subprocess,sys,threading,socket
from urllib.parse import urlsplit,parse_qs
from .routes import catalogue,spiral_route
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from pathlib import Path
from .client import Client
from .server import dumps,loads

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--port',type=int,default=15000)
    ap.add_argument('--http-port',type=int,default=8080);a=ap.parse_args()
    client=Client(a.port);token=secrets.token_hex(24)
    html=Path(__file__).with_name('dashboard.html').read_text(encoding='utf8').replace('__TOKEN__',token).encode('utf8')
    fleet={'t1':{'id':'t1','name':'Щегол Т1','client':client,'process':None,'port':a.port}}
    fleet_lock=threading.RLock()
    def public_fleet():
        with fleet_lock:
            return [{'id':d['id'],'name':d['name'],'port':d['port'],'status':d['client'].snapshot()['status']} for d in fleet.values()]
    class Handler(BaseHTTPRequestHandler):
        def reply(self,code,data,kind='application/json; charset=utf-8'):
            self.send_response(code);self.send_header('Content-Type',kind);self.send_header('Content-Length',str(len(data)))
            self.send_header('Cache-Control','no-store');self.send_header('X-Content-Type-Options','nosniff');self.send_header('X-Frame-Options','SAMEORIGIN' if urlsplit(self.path).path=='/map' else 'DENY');self.end_headers();self.wfile.write(data)
        def allowed(self):
            host=self.headers.get('Host','')
            return host in ('127.0.0.1:'+str(a.http_port),'localhost:'+str(a.http_port))
        def do_GET(self):
            if not self.allowed():self.reply(403,b'{}');return
            path=urlsplit(self.path).path
            if path=='/':self.reply(200,html,'text/html; charset=utf-8')
            elif path=='/map':
                self.reply(200,Path(__file__).with_name('map.html').read_bytes(),'text/html; charset=utf-8')
            elif self.headers.get('X-Lab-Token')==token and path=='/state':
                key=parse_qs(urlsplit(self.path).query).get('drone',['t1'])[0]
                with fleet_lock: d=fleet.get(key)
                if d is None:self.reply(404,dumps({'error':'unknown drone'}));return
                self.reply(200,dumps(d['client'].snapshot()))
            elif path=='/fleet' and self.headers.get('X-Lab-Token')==token:self.reply(200,dumps(public_fleet()))
            elif path=='/offices' and self.headers.get('X-Lab-Token')==token:
                c=catalogue();c['route']=spiral_route((54.991520,73.371512));self.reply(200,dumps(c))
            else:self.reply(404,b'{}')
        def do_POST(self):
            if not self.allowed() or self.headers.get('X-Lab-Token')!=token:self.reply(403,b'{}');return
            try:
                length=int(self.headers.get('Content-Length','0'))
                if not 0<length<65536:raise ValueError('invalid body size')
                data=loads(self.rfile.read(length))
                if not isinstance(data,dict):raise ValueError('object required')
                if self.path=='/fleet':
                    with fleet_lock:
                        if len(fleet)>=8:raise ValueError('maximum 8 simulated drones')
                        index=max(int(k[1:]) for k in fleet)+1
                        probe=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
                        probe.bind(('127.0.0.1',0));port=probe.getsockname()[1];probe.close()
                        proc=subprocess.Popen([sys.executable,'-m','fpvlab.server','--port',str(port)],cwd=Path(__file__).resolve().parents[1])
                        key='t'+str(index);fleet[key]={'id':key,'name':str(data.get('name') or 'Щегол Т'+str(index))[:60],'port':port,'process':proc,'client':Client(port)}
                    self.reply(200,dumps({'id':key,'fleet':public_fleet()}));return
                with fleet_lock: d=fleet.get(data.get('drone','t1'))
                if d is None:raise ValueError('unknown drone')
                selected=d['client']
                if self.path=='/command':
                    if not isinstance(data.get('command'),str):raise ValueError('command required')
                    self.reply(200,dumps({'id':selected.command(data['command'],data.get('args',{}))}))
                elif self.path=='/heartbeat':
                    if type(data.get('enabled')) is not bool:raise ValueError('boolean required')
                    with selected.lock:selected.heartbeat=data['enabled']
                    self.reply(200,b'{"ok":true}')
                else:self.reply(404,b'{}')
            except (ValueError,TypeError,KeyError) as e:self.reply(400,dumps({'error':str(e)}))
        def log_message(self,*args):pass
    server=ThreadingHTTPServer(('127.0.0.1',a.http_port),Handler)
    print('SIMULATION UI: http://127.0.0.1:'+str(a.http_port),flush=True)
    try:server.serve_forever()
    except KeyboardInterrupt:pass
    finally:
        server.server_close()
        for d in list(fleet.values()):
            d['client'].close()
            if d['process']:
                d['process'].terminate()
                try:d['process'].wait(timeout=3)
                except subprocess.TimeoutExpired:d['process'].kill();d['process'].wait()

if __name__=='__main__':main()
