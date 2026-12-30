"""Offline log summary/replay; does NOT retransmit commands to any endpoint."""
import argparse,json,time
from collections import Counter

def main():
    a=argparse.ArgumentParser();a.add_argument('log');a.add_argument('--play',action='store_true');a.add_argument('--speed',type=float,default=10)
    o=a.parse_args()
    if not 0<o.speed<=1000:a.error('speed must be 0..1000')
    counts=Counter();previous=None;last=None
    with open(o.log,encoding='utf8') as f:
        for line in f:
            row=json.loads(line);counts[row['kind']]+=1;last=row
            if row['kind']=='event':
                if o.play and previous is not None:time.sleep(max(0,row['sim_t']-previous)/o.speed)
                previous=row['sim_t']
                print(json.dumps(row,ensure_ascii=False))
    print(json.dumps({'records':dict(counts),'last':last},ensure_ascii=False,indent=2))

if __name__=='__main__':main()
