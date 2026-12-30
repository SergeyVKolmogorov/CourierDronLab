"""Thread-safe lab UDP client, periodic heartbeat and bounded ACK retry."""
import json
import socket
import threading
import time
import uuid
from .server import dumps,loads

class Client:
    def __init__(self,port=15000,role='controller',heartbeat=True):
        self.sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1',0));self.sock.settimeout(.05)
        self.addr=('127.0.0.1',port)
        self.cid=uuid.uuid4().hex;self.epoch=None;self.seq=0;self.clock=0.;self.speed=1.
        self.clock_wall=time.monotonic();self.lock=threading.RLock()
        self.alive=True;self.role=role;self.heartbeat=heartbeat
        self.data=None;self.events=[];self.acks={};self.pending={};self.last_rx=0
        self.status='connecting';self.last_tseq=-1;self.last_telemetry=0.
        self.thread=threading.Thread(target=self.loop,daemon=True);self.thread.start()

    def send_raw(self,obj):
        try:self.sock.sendto(dumps(obj),self.addr)
        except OSError:pass

    def command(self,cmd,args=None):
        with self.lock:
            if self.epoch is None:raise ValueError('simulator not connected yet')
            if len(self.pending)>=64:raise ValueError('too many unacknowledged commands')
            self.seq+=1;cid=uuid.uuid4().hex
            now=time.monotonic()
            sim_t=self.clock+(now-self.clock_wall)*self.speed
            m=dict(v=1,kind='command',epoch=self.epoch,client=self.cid,id=cid,seq=self.seq,
                   command=cmd,args=args or {},expires=sim_t+5)
            self.send_raw(m)
            if cmd!='HEARTBEAT':self.pending[cid]={'message':m,'sent':now,'tries':1,'started':now}
            return cid

    def loop(self):
        next_hello=next_heartbeat=0.
        while self.alive:
            now=time.monotonic()
            with self.lock:
                if now>=next_hello:
                    self.send_raw(dict(v=1,kind='hello',client=self.cid,role=self.role));next_hello=now+1
                if self.epoch and self.role=='controller' and self.heartbeat and now>=next_heartbeat:
                    self.command('HEARTBEAT');next_heartbeat=now+min(.5,1/max(1,self.speed))
                for cid,job in list(self.pending.items()):
                    if now-job['started']>max(1.5,6/max(1,self.speed)) or job['tries']>=6:
                        self.acks[cid]={'ok':False,'result':{'error':'ACK timeout: outcome UNKNOWN; check telemetry/log'}}
                        del self.pending[cid]
                    elif now-job['sent']>.3/max(1,self.speed):
                        self.send_raw(job['message']);job['sent']=now;job['tries']+=1
            try:
                raw,addr=self.sock.recvfrom(60000)
                if addr!=self.addr:continue
                m=loads(raw)
                if not isinstance(m,dict) or m.get('v')!=1:continue
                with self.lock:
                    self.last_rx=now
                    if m['kind']=='hello_rejected':self.status=m.get('reason');continue
                    if m['kind']=='hello_ack':
                        epoch=m['epoch']
                        if self.epoch and epoch!=self.epoch:
                            self.pending.clear();self.last_tseq=-1;self.data=None;self.clock=0;self.seq=0
                        self.epoch=epoch;self.status='connected'
                    if m.get('epoch')!=self.epoch:continue
                    remote=m.get('t',0)
                    if remote>=self.clock or m['kind']=='hello_ack':
                        self.clock=remote;self.speed=m.get('speed',1);self.clock_wall=now
                    if m['kind']=='telemetry' and m['seq']>self.last_tseq:
                        self.last_tseq=m['seq'];self.data=m;self.last_telemetry=time.monotonic()
                    elif m['kind']=='ack':
                        self.acks[m['id']]=m;self.pending.pop(m['id'],None)
                    elif m['kind'] in ('event','beacon'):
                        if not (m.get('data',{}).get('kind')=='command' and m.get('data',{}).get('command')=='HEARTBEAT'):
                            self.events.append(m);self.events=self.events[-160:]
                    while len(self.acks)>80:del self.acks[next(iter(self.acks))]
            except (socket.timeout,ValueError,KeyError,TypeError):pass
            except OSError:
                if self.alive:self.status='socket error'

    def snapshot(self):
        with self.lock:
            return dict(telemetry_age_s=time.monotonic()-self.last_telemetry if self.last_telemetry else None,status=self.status,heartbeat=self.heartbeat,telemetry=self.data,events=list(self.events),
                        acks=dict(self.acks),pending=list(self.pending),rx_age_s=time.monotonic()-self.last_rx if self.last_rx else None)

    def close(self):
        self.alive=False
        self.send_raw(dict(v=1,kind='bye',epoch=self.epoch,client=self.cid))
        self.thread.join(timeout=1);self.sock.close()
