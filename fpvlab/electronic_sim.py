"""Virtual hardware + sensor-fed autopilot imitation. NO flight hardware I/O."""
import math
from .model import Sim,clamp,number
from .electronics import Board,matrix,mv,clip

def wrap(a):return (a+math.pi)%(2*math.pi)-math.pi

class Estimator:
    def __init__(self):self.pos=[0.]*3;self.vel=[0.]*3;self.att=[0.]*3;self.rates=[0.]*3;self.seen={}
    def update(self,b,t,dt):
        imu=b.read('imu',t,.03)
        if imu:
            self.rates=list(imu['gyro']);r,p,y=self.att;gx,gy,gz=self.rates
            cp=max(.15,math.cos(p))
            deriv=[gx+math.sin(r)*math.tan(p)*gy+math.cos(r)*math.tan(p)*gz,
                   math.cos(r)*gy-math.sin(r)*gz,(math.sin(r)*gy+math.cos(r)*gz)/cp]
            self.att=[wrap(self.att[i]+deriv[i]*dt) for i in range(3)]
            a=mv(matrix(self.att),imu['accel']);a[2]-=9.81
            for i in range(3):self.vel[i]+=a[i]*dt;self.pos[i]+=self.vel[i]*dt
        for name,age in [('gnss',.6),('baro',.2),('lidar',.2),('compass',.2)]:
            s=b.samples.get(name);v=b.read(name,t,age)
            if v is None or self.seen.get(name)==s['t']:continue
            self.seen[name]=s['t']
            if name=='gnss':
                n=(v['lat']-b.c['home_lat'])*111320;e=(v['lon']-b.c['home_lon'])*111320*math.cos(math.radians(b.c['home_lat']))
                for i,z in enumerate([e,n]):self.pos[i]+=.25*(z-self.pos[i]);self.vel[i]+=.4*(v['vel'][i]-self.vel[i])
                # GNSS vertical speed also constrains inertial velocity drift.
                self.vel[2]+=.4*(v['vel'][2]-self.vel[2])
            elif name=='baro':self.pos[2]+=.16*(v-self.pos[2])
            elif name=='lidar':self.pos[2]+=.2*(v-self.pos[2])
            else:self.att[2]=wrap(self.att[2]+.2*wrap(v-self.att[2]))

class ElectronicSim(Sim):
    SENSOR_NAMES=('imu_failure','baro_failure','compass_failure','gnss_loss','lidar_failure')
    def __init__(self,cfg=None):
        self.board=None;super().__init__(cfg);self.board=Board(self.c);self.est=Estimator()
        self.requested={k:self.faults[k] for k in self.BOOL_FAULTS}
        self.q=[1.,0.,0.,0.];self.rates=[0.]*3;self.vi=[0.]*3;self.release_pending=None;self.last_output=(0.,[0.]*3)
        self.board.sample(0,self.pos,self.vel,self.att,self.rates,self.acc,self.requested)
        self.est.update(self.board,0,0);self.sample_sensors()
    def physical_faults(self):return dict(self.faults,**{k:self.requested[k] for k in self.SENSOR_NAMES+('motor_failure',)})
    def before_step(self,dt):
        b=self.board
        for name,sensor,age in [('imu_failure','imu',.03),('baro_failure','baro',.2),('compass_failure','compass',.2),('gnss_loss','gnss',.6),('lidar_failure','lidar',.2)]:
            # An out-of-range lidar is not a failed lidar.
            stale=b.read(sensor,self.t-dt,age) is None
            if sensor=='lidar' and self.pos[2]>12:stale=False
            self.faults[name]=self.requested[name] or stale
        self.faults['motor_failure']=self.requested['motor_failure'] or any(b.faults['esc_%d_failure'%i] for i in range(4))
        self.faults['autopilot_failure']=self.requested['autopilot_failure'] or b.brownout
    def desired_velocity(self):
        # The guidance loop sees the estimator output, not the true plant position.
        truth_pos,truth_vel=self.pos,self.vel
        self.pos,self.vel=list(self.est.pos),list(self.est.vel)
        try:return super().desired_velocity()
        finally:self.pos,self.vel=truth_pos,truth_vel
    def control(self,wanted,dt):
        if wanted is None:
            # A single failed ESC does not magically remove power from the others.
            if self.faults['motor_failure'] and not self.faults['autopilot_failure'] and not self.faults['power_off']:
                return self.last_output
            return 0,[0.]*3
        if not self.armed or self.mode=='ARMED':return 0,[0.]*3
        e=self.est;m=self.c['empty_mass_kg']+self.payload
        err=[wanted[i]-e.vel[i] for i in range(3)]
        for i in range(3):self.vi[i]=clip(self.vi[i]+err[i]*dt,-2,2)
        accel=[clip(1.8*err[i]+.4*self.vi[i],-4,4) for i in range(3)]
        yaw=e.att[2];ax=math.cos(yaw)*accel[0]+math.sin(yaw)*accel[1];ay=-math.sin(yaw)*accel[0]+math.cos(yaw)*accel[1]
        target=[clip(-math.atan2(ay,9.81+accel[2]),-.5,.5),clip(math.atan2(ax,9.81+accel[2]),-.5,.5),0.]
        rd=[clip(5*wrap(target[i]-e.att[i]),-2,2) for i in range(3)]
        torque=[clip(self.board.inertia[i]*10*(rd[i]-e.rates[i]),-1.5,1.5) for i in range(3)]
        total=m*(9.81+accel[2])/max(.4,math.cos(e.att[0])*math.cos(e.att[1]))
        self.last_output=(total,list(torque))
        return total,torque
    def integrate_motion(self,wanted,dt):
        b=self.board;steps=max(1,math.ceil(dt/.0025));h=dt/steps;impact=None
        for _ in range(steps):
            now=self.t-dt+(_+1)*h;self.est.update(b,now,h)
            total,torque=self.control(wanted,h)
            actual=b.drive(h,total,torque,self.armed,self.physical_faults())
            I=b.inertia;w=self.rates
            cross=[(I[2]-I[1])*w[1]*w[2],(I[0]-I[2])*w[0]*w[2],(I[1]-I[0])*w[0]*w[1]]
            if self.pos[2]>.01 or sum(b.thrust)>(self.c['empty_mass_kg']+self.payload)*9.81:
                self.rates=[clip(w[i]+(actual[i]-cross[i]-.025*w[i])/I[i]*h,-30,30) for i in range(3)]
            else:self.rates=[0.]*3
            q0,q1,q2,q3=self.q;wx,wy,wz=self.rates
            dq=[-q1*wx-q2*wy-q3*wz,q0*wx+q2*wz-q3*wy,q0*wy-q1*wz+q3*wx,q0*wz+q1*wy-q2*wx]
            self.q=[self.q[i]+.5*dq[i]*h for i in range(4)];norm=math.sqrt(sum(x*x for x in self.q));self.q=[x/norm for x in self.q]
            a,x,y,z=self.q
            self.att=[math.atan2(2*(a*x+y*z),1-2*(x*x+y*y)),math.asin(clip(2*(a*y-z*x),-1,1)),math.atan2(2*(a*z+x*y),1-2*(y*y+z*z))]
            R=matrix(self.att);mass=self.c['empty_mass_kg']+self.payload
            rel=[self.vel[0]-self.c['wind_e_mps'],self.vel[1]-self.c['wind_n_mps'],self.vel[2]]
            self.acc=[R[i][2]*sum(b.thrust)/mass-(.08*rel[i]*abs(rel[i])+.12*rel[i])/mass-(9.81 if i==2 else 0) for i in range(3)]
            if self.pos[2]<=0 and self.acc[2]<0:self.acc=[0.]*3;self.vel=[0.]*3
            for i in range(3):self.vel[i]+=self.acc[i]*h;self.pos[i]+=self.vel[i]*h
            if self.pos[2]<0:
                impact=max(impact or 0,abs(self.vel[2]));self.pos[2]=0;self.vel=[0.]*3
            b.sample(now,self.pos,self.vel,self.att,self.rates,self.acc,self.physical_faults())
        self.gyro=list(self.rates);self.last_att=list(self.att)
        if self.pos[2]<=0 and (impact is not None or self.mode=='LAND'):
            if (impact or 0)>2 or self.mode=='UNCONTROLLED':
                self.crashed=True;self.activate_air('impact');self.mode_to('CRASHED','impact')
            elif self.mode=='LAND':
                self.mode_to('DELIVERY' if self.landing_destination=='delivery' else 'LANDED','touchdown')
                self.event('motors_stopped',destination=self.landing_destination)
                if self.mode=='DELIVERY':self.delivery_start=self.t;self.delivery_prompt=self.t;self.replace_wait=False
            if self.mode in ('DELIVERY','LANDED','CRASHED'):self.armed=False
        if self.release_pending is not None and b.lock_position<=.02:
            emergency=self.release_pending;self.release_pending=None
            try:
                super().release(emergency);b.lock_target=True
            except ValueError as ex:self.event('release_failed',error=str(ex))
    def update_power(self,dt):
        b=self.board.bank;active=[i for i in range(3) if b.connected[i]]
        self.soc=sum(b.soc[i] for i in active)/len(active) if active else 0
        self.current=b.current;self.voltage=self.board.rails['vbat'];self.battery_temp=sum(b.temp)/3
    def video_ok(self):
        return super().video_ok() and (self.board is None or self.board.rails['12v_video']>10)
    def gnss_ok(self):
        if self.board is None:return super().gnss_ok()
        return not self.faults['power_off'] and not self.faults['gnss_loss'] and self.board.read('gnss',self.t,.6) is not None

    def sample_sensors(self):
        super().sample_sensors()
        if self.board is None:return
        b=self.board;s=self.last_sensors;t=self.t
        g=b.read('gnss',t,.6)
        s['gnss']={'ok':bool(g) and self.gnss_ok(),'fix':3 if g else 0,'satellites':14 if g else 0,
            'hdop':1. if g else None,'lat':g['lat'] if g else None,'lon':g['lon'] if g else None,'alt_m':g['alt_m'] if g else None}
        for name,key,age in [('baro','alt_m',.2),('lidar','range_m',.2),('compass','heading_deg',.2)]:
            v=b.read(name,t,age)
            s[name]={'ok':v is not None,key:math.degrees(v)%360 if name=='compass' and v is not None else v}
        v=b.read('imu',t,.03);s['imu']={'ok':v is not None,'accel_body_mps2':v['accel'] if v else None,'gyro_rad_s':v['gyro'] if v else None}
        v=b.read('gpio',t,.2)
        if v:
            self.gear=v['gear_down'];self.lock_closed=v['lock_closed']
            s['switches'].update(v)
        else:
            for k in ('gear_down','gear_up','lock_closed'):s['switches'][k]=None
    def set_fault(self,name,value):
        if self.board is None:return super().set_fault(name,value)
        b=self.board
        if name in b.faults:
            if type(value) is not bool:raise ValueError('electronics faults require boolean')
            b.faults[name]=value;self.event('electronics_fault',name=name,value=value);return
        super().set_fault(name,value)
        if name in self.requested:self.requested[name]=value
        if name=='soc':b.bank.soc=[float(value)]*3
        if name=='battery_temp':b.bank.temp=[float(value)]*3
    def release(self,emergency=False):
        if not self.cargo_installed:raise ValueError('no cargo')
        if self.faults['lock_failure']:raise ValueError('lock actuator failure')
        if not emergency and (self.armed or self.airborne()):raise ValueError('motors must be stopped on ground')
        if self.release_pending is None:
            self.release_pending=emergency;self.board.lock_target=False
            self.event('lock_servo_command',emergency=emergency)
    def land(self,reason,emergency=False,destination='ground'):
        if self.board:self.board.gear_target=True
        super().land(reason,emergency,destination)
        if self.board:self.gear=self.board.gear_position>=.98
    def command(self,cmd,a=None):
        a=a or {}
        result=super().command(cmd,a)
        if self.board:
            if cmd=='GEAR':self.board.gear_target=a.get('down',True);self.gear=self.board.gear_position>=.98
            if cmd=='BATTERY_REPLACE':self.board.bank.soc=[1.]*3;self.board.bank.temp=[self.battery_temp]*3
            if cmd=='LOAD_PAYLOAD':self.board.lock_target=True
        return result
    def telemetry(self,debug=False):
        d=super().telemetry(debug);d['electronics']=self.board.snapshot(self.t)
        d['autopilot_imitation']={'estimator':'complementary IMU/GNSS/baro/lidar, not EKF',
            'position_enu_m':list(self.est.pos),'velocity_enu_mps':list(self.est.vel),'attitude_rad':list(self.est.att),
            'inner_loop_hz':400,'firmware':'Python imitation, NOT ArduPilot/Betaflight'}
        d['actuators'].pop('motor_rpm_illustrative',None);d['actuators']['motor_rpm']=list(self.board.rpm)
        d['model']='functional-electronics-6dof-v0.2.3';return d
