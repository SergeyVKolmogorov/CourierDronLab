import argparse,json,time
from .client import Client

def main():
    a=argparse.ArgumentParser(description='Simulation-only operator console')
    a.add_argument('--port',type=int,default=15000);a.add_argument('--no-heartbeat',action='store_true')
    a.add_argument('--watch',type=float,default=0);a.add_argument('command',nargs='?',default='STATUS');a.add_argument('args',nargs='?',default='{}')
    o=a.parse_args();c=Client(o.port,heartbeat=not o.no_heartbeat)
    try:
        end=time.monotonic()+5
        while c.epoch is None and time.monotonic()<end:time.sleep(.02)
        if c.epoch is None:raise SystemExit('No simulator HELLO response; check port and blackout scenario')
        cid=c.command(o.command,json.loads(o.args));end=time.monotonic()+7
        while cid not in c.acks and time.monotonic()<end:time.sleep(.02)
        print(json.dumps(c.acks.get(cid,{'error':'ACK unknown'}),ensure_ascii=False,indent=2))
        end=time.monotonic()+o.watch
        while time.monotonic()<end:
            print(json.dumps(c.snapshot(),ensure_ascii=False));time.sleep(1)
    finally:c.close()

if __name__=='__main__':main()
