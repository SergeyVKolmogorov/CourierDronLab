"""Independent, bounded stochastic uplink/downlink queues. No RF hardware."""
import heapq
import random

class Link:
    def __init__(self, sim):
        self.sim=sim
        self.rng=random.Random(sim.c['seed']+100)
        self.q=[]
        self.serial=0
        self.stats={d:{'offered':0,'dropped':0,'delivered':0,'overflow':0,'expired':0} for d in ('up','down')}

    def offer(self, direction, payload, peer, ttl=8.0):
        s,c=self.sim,self.sim.c
        stat=self.stats[direction]
        stat['offered']+=1
        blackout=s.faults['uplink_blackout' if direction=='up' else 'downlink_blackout']
        override=s.overrides['uplink_loss' if direction=='up' else 'downlink_loss']
        loss=override if override is not None else min(.98,c['link_loss']+max(0,10-s.margin())*.025+.1*c['weather'])
        if blackout or self.rng.random()<loss:
            stat['dropped']+=1; return
        if len(self.q)>=c['link_queue_limit']:
            stat['overflow']+=1; return
        delay=max(0,c['link_latency_s']+self.rng.uniform(-c['link_jitter_s'],c['link_jitter_s']))
        delay+=max(0,10-s.margin())*.01
        self.serial+=1
        heapq.heappush(self.q,(s.t+delay,self.serial,direction,payload,peer,s.t+ttl))

    def ready(self):
        while self.q and self.q[0][0]<=self.sim.t:
            _,_,direction,payload,peer,expiry=heapq.heappop(self.q)
            if self.sim.t>expiry:
                self.stats[direction]['expired']+=1
                continue
            self.stats[direction]['delivered']+=1
            yield direction,payload,peer
