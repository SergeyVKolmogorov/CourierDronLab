"""UDP/JSON lab protocol, deliberately no serial devices or flight hardware."""
import argparse
import collections
import json
import math
import socket
import time
import uuid
from pathlib import Path
from .model import Sim, config
from .electronic_sim import ElectronicSim
from .link import Link

MAX_PACKET=60000
VERSION=1

def dumps(obj):
    return json.dumps(obj,ensure_ascii=False,allow_nan=False,separators=(',',':')).encode('utf8')

def loads(data):
    def bad(x): raise ValueError('non-finite JSON')
    return json.loads(data,parse_constant=bad)

class Server:
    def __init__(self, cfg=None, bind='127.0.0.1',port=15000,scenario=None,log_dir='logs',speed=1.0,debug=False,backend='electronics'):
        if backend not in ('electronics','simple'):raise ValueError('unknown backend')
        self.sim=(ElectronicSim if backend=='electronics' else Sim)(cfg)
        self.link=Link(self.sim)
        self.speed=speed
        if not math.isfinite(speed) or not .1<=speed<=100: raise ValueError('speed 0.1..100')
        if bind!='127.0.0.1': raise ValueError('lab server deliberately binds to localhost only')
        self.sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        self.sock.bind((bind,port))
        self.sock.setblocking(False)
        self.port=self.sock.getsockname()[1]
        self.epoch=uuid.uuid4().hex
        self.peers={}
        self.controller=None
        self.cache=collections.OrderedDict()
        self.debug=debug
        self.scenario=sorted(scenario or [],key=lambda x:x['at'])
        self.next_event=0
        self.next_telemetry=0.0
        self.bridge=None
        self.tseq=0
        path=Path(log_dir); path.mkdir(parents=True,exist_ok=True)
        run=time.strftime('%Y%m%d_%H%M%S')+'_'+self.epoch[:6]
        self.log=(path/(run+'.jsonl')).open('w',encoding='utf8')
        self.record('metadata',config=self.sim.c,epoch=self.epoch,model=backend,simulation_only=True)
        self.closed=False

    def record(self,kind,**kw):
        self.log.write(json.dumps(dict(kind=kind,sim_t=self.sim.t,**kw),ensure_ascii=False,allow_nan=False)+'\n')

    def envelope(self,kind,**kw):
        return dict(v=VERSION,epoch=self.epoch,kind=kind,t=self.sim.t,speed=self.speed,**kw)

    def reply(self,obj,addr):
        self.link.offer('down',dumps(obj),addr)

    def receive(self):
        # Bound work per tick: malformed/flooded input cannot starve physics.
        for _ in range(128):
            try: raw,addr=self.sock.recvfrom(MAX_PACKET+1)
            except BlockingIOError: break
            if len(raw)>MAX_PACKET: continue
            try:
                m=loads(raw)
                if not isinstance(m,dict) or m.get('v')!=VERSION: continue
                if m.get('kind')=='hello':
                    cid=m.get('client'); role=m.get('role','observer')
                    if not isinstance(cid,str) or not 1<=len(cid)<=64 or role not in ('controller','observer'): continue
                    if addr not in self.peers:
                        if len(self.peers)>=self.sim.c['max_peers']: continue
                        if role=='controller' and self.controller not in (None,addr):
                            self.reply(self.envelope('hello_rejected',reason='controller already connected'),addr); continue
                        self.peers[addr]={'client':cid,'role':role,'seq':-1,'seen':time.monotonic()}
                        if role=='controller': self.controller=addr
                    elif self.peers[addr]['client']!=cid: continue
                    self.peers[addr]['seen']=time.monotonic()
                    self.reply(self.envelope('hello_ack',client=cid,role=self.peers[addr]['role']),addr)
                elif m.get('kind')=='bye' and addr in self.peers and m.get('epoch')==self.epoch and m.get('client')==self.peers[addr]['client']:
                    del self.peers[addr]
                    if self.controller==addr: self.controller=None
                elif addr in self.peers and m.get('kind')=='command':
                    peer=self.peers[addr]
                    if m.get('epoch')!=self.epoch or m.get('client')!=peer['client']: continue
                    peer['seen']=time.monotonic()
                    if peer['role']!='controller': continue
                    self.link.offer('up',m,addr)
            except (ValueError,TypeError,UnicodeError,OverflowError): continue

    def process(self,m,addr):
        if addr not in self.peers: return
        cid=m.get('id')
        if not isinstance(cid,str) or not 1<=len(cid)<=64: return
        key=(self.peers[addr]['client'],cid)
        if key in self.cache:
            self.reply(self.cache[key],addr)
            return
        accepted=False
        try:
            expires=m.get('expires')
            seq=m.get('seq')
            if type(expires) not in (int,float) or not math.isfinite(expires) or not self.sim.t<=expires<=self.sim.t+10:
                raise ValueError('command expired or invalid TTL')
            if type(seq) is not int or seq<0: raise ValueError('bad sequence')
            cmd=m.get('command')
            if not isinstance(cmd,str): raise ValueError('bad command')
            if cmd!='HEARTBEAT' and seq<=self.peers[addr]['seq']: raise ValueError('stale command sequence')
            if cmd=='INJECT':
                args=m.get('args',{})
                if not isinstance(args,dict): raise ValueError('args must be object')
                self.sim.set_fault(args.get('name'),args.get('value'))
                result={'injected':args.get('name')}
            else:
                result=self.sim.command(cmd,m.get('args',{}))
            if cmd!='HEARTBEAT': self.peers[addr]['seq']=seq
            accepted=True
        except (ValueError,TypeError,KeyError,OverflowError) as e:
            result={'error':str(e)}
        if m.get('command')!='HEARTBEAT':
            self.sim.last_service_command={'command':m.get('command'),'status':'Принято' if accepted else 'Отклонено','t':self.sim.t,'error':result.get('error')}
        if isinstance(m.get('command'),str) and m['command']!='HEARTBEAT':
            self.sim.last_service_command={'command':m['command'],'status':'accepted' if accepted else 'rejected','t':self.sim.t}
        ack=self.envelope('ack',id=cid,ok=accepted,result=result)
        self.cache[key]=ack
        while len(self.cache)>2048: self.cache.popitem(last=False)
        self.reply(ack,addr)
        self.record('received_command',message=m,ok=accepted,result=result)

    def tick(self):
        self.receive()
        while self.next_event<len(self.scenario) and self.scenario[self.next_event]['at']<=self.sim.t:
            e=self.scenario[self.next_event]; self.next_event+=1
            if 'fault' in e: self.sim.set_fault(e['fault'],e['value'])
            elif 'command' in e:
                # Local test harness injection bypasses radio, and is labelled in the log.
                self.record('harness_injection',event=e)
                try: self.sim.command(e['command'],e.get('args',{}))
                except ValueError as ex: self.sim.event('harness_rejected',error=str(ex))
            else: raise ValueError('scenario requires fault or command')
        for direction,payload,peer in self.link.ready():
            if direction=='up': self.process(payload,peer)
            else:
                try: self.sock.sendto(payload,peer)
                except OSError: pass
        self.sim.step()
        if self.sim.t>=self.next_telemetry:
            self.next_telemetry=self.sim.t+1/self.sim.c['telemetry_hz']
            self.tseq+=1
            message=self.envelope('telemetry',seq=self.tseq,data=self.sim.telemetry(self.debug),link_stats=self.link.stats)
            self.record('telemetry',data=message)
            if not self.sim.faults['power_off'] and not self.sim.faults['autopilot_failure']:
                for addr in list(self.peers): self.reply(message,addr)
                if self.bridge: self.bridge.send(self.sim)
        for e in self.sim.events:
            self.record('event',data=e)
            # Beacon broadcasts use a separate virtual radio. They survive command blackouts.
            if e['kind']=='independent_beacon':
                for addr in list(self.peers):
                    try: self.sock.sendto(dumps(self.envelope('beacon',data=e)),addr)
                    except OSError: pass
            else:
                for addr in list(self.peers): self.reply(self.envelope('event',data=e),addr)
        self.sim.events.clear()
        for addr,peer in list(self.peers.items()):
            if time.monotonic()-peer['seen']>30:
                del self.peers[addr]
                if self.controller==addr: self.controller=None

    def run(self,duration=None):
        deadline=time.monotonic()
        try:
            while duration is None or self.sim.t<duration:
                self.tick()
                deadline+=self.sim.c['dt']/self.speed
                wait=max(0,deadline-time.monotonic())
                # Monotonic fixed-step scheduling; overload does not silently skip physics.
                if wait: time.sleep(wait)
        except KeyboardInterrupt: pass
        finally: self.close()

    def close(self):
        if self.closed: return
        self.closed=True
        self.record('finished',telemetry=self.sim.telemetry(True),link_stats=self.link.stats)
        self.log.close(); self.sock.close()
        if self.bridge: self.bridge.close()

def main():
    ap=argparse.ArgumentParser(description='OFFLINE FPV courier simulation lab')
    ap.add_argument('--backend',choices=['electronics','simple'],default='electronics')
    ap.add_argument('--config',default='configs/default.json')
    ap.add_argument('--scenario')
    ap.add_argument('--port',type=int,default=15000)
    ap.add_argument('--speed',type=float,default=1)
    ap.add_argument('--duration',type=float)
    ap.add_argument('--log-dir',default='logs')
    ap.add_argument('--debug-truth',action='store_true')
    ap.add_argument('--mp',action='store_true',help='optional outbound-only MAVLink display on UDP 14550')
    a=ap.parse_args()
    cfg=loads(Path(a.config).read_bytes())
    scenario=loads(Path(a.scenario).read_bytes()) if a.scenario else None
    s=Server(cfg,port=a.port,scenario=scenario,log_dir=a.log_dir,speed=a.speed,debug=a.debug_truth,backend=a.backend)
    if a.mp:
        try:
            from .mavlink_display import Display
            s.bridge=Display()
        except Exception:
            s.close()
            raise
    print('SIMULATION ONLY | UDP localhost:'+str(s.port)+' | Ctrl+C to stop',flush=True)
    s.run(a.duration)

if __name__=='__main__': main()
