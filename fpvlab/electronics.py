"""Functional virtual board, not silicon or vendor firmware emulation. SI units."""
import math,random,struct
from collections import deque,Counter

def clip(x,a,b):return max(a,min(b,x))
def ubx(payload,cls=1,mid=7):
    body=bytes((cls,mid))+struct.pack('<H',len(payload))+payload
    a=b=0
    for x in body:a=(a+x)&255;b=(b+a)&255
    return b'\xb5\x62'+body+bytes((a,b))
def unubx(frame):
    if len(frame)<8 or frame[:2]!=b'\xb5\x62':raise ValueError('UBX header')
    if len(frame)!=8+struct.unpack_from('<H',frame,4)[0]:raise ValueError('UBX length')
    if ubx(frame[6:-2],frame[2],frame[3])!=frame:raise ValueError('UBX checksum')
    return frame[6:-2]
def tfmini(distance_m):
    raw=b'\x59\x59'+struct.pack('<HHH',round(clip(distance_m*100,0,65534)),150,2048)
    return raw+bytes((sum(raw)&255,))
def untfmini(raw):
    if len(raw)!=9 or raw[:2]!=b'\x59\x59' or sum(raw[:8])&255!=raw[8]:raise ValueError('TFmini frame')
    return struct.unpack_from('<H',raw,2)[0]/100

def matrix(att):
    r,p,y=att;cr,sr=math.cos(r),math.sin(r);cp,sp=math.cos(p),math.sin(p);cy,sy=math.cos(y),math.sin(y)
    return [[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],
            [sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]]
def mv(R,v):return [sum(R[i][j]*v[j] for j in range(3)) for i in range(3)]
def tmv(R,v):return [sum(R[j][i]*v[j] for j in range(3)) for i in range(3)]

class Bus:
    def __init__(self):self.trace=deque(maxlen=24);self.counts=Counter();self.errors=Counter()
    def transfer(self,t,bus,device,raw,ok=True):
        self.counts[bus]+=1
        if not ok:self.errors[device]+=1
        self.trace.append(dict(t=round(t,4),bus=bus,device=device,bytes=len(raw),hex=raw[:32].hex(),ok=ok))
        return raw if ok else None

class PackBank:
    def __init__(self,c):
        self.c=c;self.soc=[1.0]*3;self.temp=[20.0]*3;self.connected=[True]*3
        self.voltage=16.8;self.current=0;self.branch=[0.0]*3
    def step(self,dt,power,faults):
        conduct=[];ocv=[]
        for i in range(3):
            self.connected[i]=not faults.get('pack_%d_disconnect'%i,False)
            resistance=max(.001,self.c['internal_resistance_ohm']*3*(1+max(0,15-self.temp[i])*.04))
            conduct.append(1/resistance if self.connected[i] and self.soc[i]>0 else 0)
            ocv.append(12+4.8*self.soc[i])
        G=sum(conduct)
        if G:
            E=sum(g*v for g,v in zip(conduct,ocv))/G
            # The high-voltage root; outside available power the model collapses the bus.
            disc=E*E-4*max(0,power)/G
            self.voltage=(E+math.sqrt(disc))/2 if disc>=0 else E/2
            self.branch=[g*(v-self.voltage) for g,v in zip(conduct,ocv)]
        else:self.voltage=0;self.branch=[0.0]*3
        self.current=sum(self.branch)
        for i,I in enumerate(self.branch):
            cap=self.c['battery_ah']/3*clip(1-max(0,10-self.temp[i])*.012,.45,1)
            self.soc[i]=clip(self.soc[i]-I*dt/(cap*3600),0,1)
            self.temp[i]+=(self.c['temperature_c']-self.temp[i])*dt/900+I*I/max(.001,conduct[i] or 1)*dt/1800
    def snapshot(self):
        return [dict(index=i,series_cells=4,soc=round(self.soc[i],5),temperature_c=round(self.temp[i],2),
            connected=self.connected[i],current_a=round(self.branch[i],3),cell_voltage_mean=(12+4.8*self.soc[i])/4) for i in range(3)]

class Board:
    def __init__(self,c):
        self.c=c;self.rng=random.Random(c['seed']+140);self.bus=Bus();self.bank=PackBank(c)
        self.faults={name:False for name in ['i2c_stuck','spi_stuck','gnss_uart_cut','imu_stuck','bec_5v_failure',
            'gear_sensor_stuck','lock_sensor_stuck','bec_12v_failure']+['esc_%d_failure'%i for i in range(4)]+['pack_%d_disconnect'%i for i in range(3)]}
        self.omega=[0.0]*4;self.pwm=[1000]*4;self.thrust=[0.0]*4;self.rpm=[0.0]*4
        self.gear_target=True;self.gear_position=1.;self.lock_target=True;self.lock_position=1.
        self.samples={};self.next={};self.rails={'vbat':16.8,'5v':5.,'3v3':3.3,'12v_video':12.}
        self.kf=1.8e-5;self.km_over_kf=.018;self.inertia=[.075,.075,.13]
        arm=.570/(2*math.sqrt(2));self.arms=[(arm,-arm),(-arm,-arm),(-arm,arm),(arm,arm)]
        self.spins=[1,-1,1,-1];self.electrical_power=8.;self.brownout=False
    def drive(self,dt,total,torque,enabled,simfaults):
        self.bank.step(dt,self.electrical_power if not simfaults['power_off'] else 0,self.faults)
        v=0 if simfaults['power_off'] else self.bank.voltage
        self.rails={'vbat':v,'5v':5. if v>=7 and not self.faults['bec_5v_failure'] else 0.,
                    '3v3':3.3 if v>=7 and not self.faults['bec_5v_failure'] else 0.,'12v_video':12. if v>=13 and not self.faults['bec_12v_failure'] else 0.}
        self.brownout=self.rails['3v3']<3
        enabled=enabled and not self.brownout and not simfaults['autopilot_failure']
        a=self.arms[0][0];maxomega=v*880*2*math.pi/60*.72
        for i,(x,y) in enumerate(self.arms):
            F=max(0,total/4+y*torque[0]/(4*a*a)-x*torque[1]/(4*a*a)+self.spins[i]*torque[2]/(4*self.km_over_kf))
            target=min(maxomega,math.sqrt(F/self.kf)) if enabled else 0
            self.pwm[i]=round(1000+1000*target/max(1,maxomega))
            failed=self.faults['esc_%d_failure'%i] or (i==0 and simfaults['motor_failure'])
            if failed:target=0
            self.omega[i]+=(target-self.omega[i])*(1-math.exp(-dt/.07))
            self.thrust[i]=self.kf*self.omega[i]**2;self.rpm[i]=self.omega[i]*60/(2*math.pi)
        # Momentum-theory power proxy, calibrated only after thrust-stand measurements.
        self.electrical_power=8+sum(F**1.5/.25 for F in self.thrust)
        if not simfaults['gear_jam']:self.gear_position+=clip(float(self.gear_target)-self.gear_position,-dt/1.5,dt/1.5)
        if not simfaults['lock_failure']:self.lock_position+=clip(float(self.lock_target)-self.lock_position,-dt/.5,dt/.5)
        return [sum(y*F for (x,y),F in zip(self.arms,self.thrust)),
                sum(-x*F for (x,y),F in zip(self.arms,self.thrust)),
                sum(s*F*self.km_over_kf for s,F in zip(self.spins,self.thrust))]
    def put(self,t,name,bus,raw,value,ok):
        data=self.bus.transfer(t,bus,name,raw,ok)
        if data is not None:self.samples[name]={'t':t,'value':value}
    def due(self,t,name,hz):
        if t+1e-8<self.next.get(name,0):return False
        self.next[name]=t+1/hz;return True
    def sample(self,t,pos,vel,att,rates,acc,f):
        R=matrix(att);alive=not self.brownout and not f['power_off']
        if self.due(t,'imu',400):
            sf=tmv(R,[acc[0],acc[1],acc[2]+9.81]);values=[x+self.rng.gauss(0,.008) for x in sf]+[x+self.rng.gauss(0,.0004) for x in rates]
            raw=struct.pack('<6f',*values);decoded=struct.unpack('<6f',raw)
            ok=alive and not f['imu_failure'] and not self.faults['spi_stuck'] and not self.faults['imu_stuck']
            self.put(t,'imu','SPI1',raw,{'accel':list(decoded[:3]),'gyro':list(decoded[3:])},ok)
        if self.due(t,'baro',25):
            pressure=101325*max(.01,1-pos[2]/44330)**5.255
            raw=struct.pack('<f',pressure+self.rng.gauss(0,1.2));p=struct.unpack('<f',raw)[0]
            self.put(t,'baro','I2C1',raw,44330*(1-(max(1,p)/101325)**(1/5.255)),alive and not f['baro_failure'] and not self.faults['i2c_stuck'])
        if self.due(t,'compass',50):
            heading=att[2]+self.rng.gauss(0,.001)
            raw=struct.pack('<hhh',int(1000*math.cos(heading)),int(-1000*math.sin(heading)),300)
            mx,my,mz=struct.unpack('<hhh',raw)
            self.put(t,'compass','I2C2',raw,math.atan2(-my,mx),alive and not f['compass_failure'] and not self.faults['i2c_stuck'])
        if self.due(t,'gnss',10):
            lat=self.c['home_lat']+(pos[1]+self.rng.gauss(0,.15))/111320
            lon=self.c['home_lon']+(pos[0]+self.rng.gauss(0,.15))/(111320*math.cos(math.radians(self.c['home_lat'])))
            payload=bytearray(92);struct.pack_into('<I',payload,0,int(t*1000)&0xffffffff)
            payload[20]=3;payload[21]=1;payload[23]=14
            struct.pack_into('<iiii',payload,24,round(lon*1e7),round(lat*1e7),round(pos[2]*1000),round(pos[2]*1000))
            struct.pack_into('<iii',payload,48,round(vel[1]*1000),round(vel[0]*1000),round(-vel[2]*1000))
            struct.pack_into('<H',payload,76,100)
            raw=ubx(bytes(payload));d=unubx(raw);lo,la,h,msl=struct.unpack_from('<iiii',d,24);vn,ve,vd=struct.unpack_from('<iii',d,48)
            value={'lat':la*1e-7,'lon':lo*1e-7,'alt_m':msl*.001,'vel':[ve*.001,vn*.001,-vd*.001]}
            self.put(t,'gnss','UART_GNSS',raw,value,alive and not f['gnss_loss'] and not self.faults['gnss_uart_cut'])
        if self.due(t,'lidar',20):
            raw=tfmini(max(0,pos[2]));self.put(t,'lidar','UART_LIDAR',raw,untfmini(raw),alive and not f['lidar_failure'] and pos[2]<=12)
        if self.due(t,'adc',20):
            vals=[self.bank.voltage,self.bank.current,sum(self.bank.temp)/3];raw=struct.pack('<3f',*vals)
            self.put(t,'adc','ADC',raw,list(struct.unpack('<3f',raw)),alive)
        if self.due(t,'gpio',50):
            down=self.gear_position>=.98 and not self.faults['gear_sensor_stuck'];up=self.gear_position<=.02
            locked=self.lock_position>=.98 and not self.faults['lock_sensor_stuck']
            raw=bytes((down,up,locked));self.put(t,'gpio','GPIO',raw,dict(gear_down=down,gear_up=up,lock_closed=locked),alive)
    def read(self,name,t,age):
        s=self.samples.get(name)
        return s['value'] if s is not None and t-s['t']<=age else None
    def snapshot(self,t):
        return {'fidelity':'functional, NOT firmware/silicon exact','rails_v':dict(self.rails),'brownout':self.brownout,
            'packs':self.bank.snapshot(),'motors':[dict(index=i,pwm_us=self.pwm[i],rpm=round(self.rpm[i],1),thrust_n=round(self.thrust[i],3),
                esc_current_a_estimate=round(self.thrust[i]**1.5/.25/max(1,self.bank.voltage),2)) for i in range(4)],
            'servos':{'gear_position':self.gear_position,'gear_target_down':self.gear_target,'lock_position':self.lock_position},
            'sample_age_s':{k:round(t-v['t'],4) for k,v in self.samples.items()},'bus_transactions':dict(self.bus.counts),
            'bus_errors':dict(self.bus.errors),'bus_trace':list(self.bus.trace),'faults':dict(self.faults)}
