"""Reduced-order, software-only courier quadrotor model. SI units, ENU frame."""
import copy
import math
import random

DEFAULT = {
    "dt": 0.05, "telemetry_hz": 5, "seed": 42,
    "home_lat": 55.0, "home_lon": 37.0,
    "empty_mass_kg": 2.0, "payload_kg": 1.0,
    "battery_ah": 15.0, "nominal_voltage": 14.4,
    "hover_power_w": 360.0, "internal_resistance_ohm": 0.035,
    "cruise_mps": 13.8889, "climb_mps": 2.0, "descent_mps": 0.6,
    "safe_alt_m": 60.0, "max_alt_m": 120.0, "radius_m": 7000.0,
    "command_timeout_s": 60.0, "manual_lease_s": 2.0,
    "soc_rtl": 0.30, "soc_land": 0.20, "reserve": 0.20,
    "temperature_c": 20.0, "wind_e_mps": 0.0, "wind_n_mps": 0.0,
    "weather": 0.0, "link_base_margin_db": 30.0,
    "link_latency_s": 0.06, "link_jitter_s": 0.03,
    "link_loss": 0.003, "link_queue_limit": 4096,
    "night": False, "max_peers": 8, "default_route_enabled": False, "command_band_mhz":868.0, "backup_band_mhz":2400.0, "video_band_mhz":5800.0, "beacon_band_mhz":433.0
}

def clamp(x, a, b):
    return max(a, min(b, x))

def number(x, a, b, name='number'):
    if isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x):
        raise ValueError(name + ': finite number required')
    if not a <= x <= b:
        raise ValueError(name + ': out of range')
    return float(x)

def config(values=None):
    c = copy.deepcopy(DEFAULT)
    if values:
        if set(values) - set(c):
            raise ValueError('unknown configuration keys: ' + str(set(values)-set(c)))
        c.update(values)
    for k, v in c.items():
        if k in ('night','default_route_enabled'):
            if type(v) is not bool: raise ValueError('night must be bool')
        else:
            number(v, -1000000, 1000000, k)
    for k in ('dt','telemetry_hz','battery_ah','nominal_voltage','hover_power_w',
              'empty_mass_kg','cruise_mps','climb_mps','descent_mps','command_timeout_s',
              'manual_lease_s','max_alt_m','radius_m'):
        if c[k] <= 0: raise ValueError(k + ' must be positive')
    if not .01 <= c['dt'] <= .1: raise ValueError('dt must be 0.01..0.1')
    if not 1 <= c['telemetry_hz'] <= 20: raise ValueError('telemetry_hz must be 1..20')
    if not 0 <= c['soc_land'] < c['soc_rtl'] < 1: raise ValueError('SOC thresholds')
    if not 0 < c['reserve'] < 1: raise ValueError('reserve')
    if not 0 <= c['payload_kg'] <= 1: raise ValueError('payload_kg')
    if c['empty_mass_kg'] + c['payload_kg'] > 3: raise ValueError('mass exceeds 3 kg')
    if not 0 <= c['safe_alt_m'] <= c['max_alt_m']: raise ValueError('safe_alt_m')
    for k in ('weather','link_loss'):
        if not 0 <= c[k] <= 1: raise ValueError(k)
    for k in ('max_peers','link_queue_limit','seed'):
        if type(c[k]) is not int or c[k] < 1: raise ValueError(k + ' must be positive integer')
    for k in ('link_latency_s','link_jitter_s','internal_resistance_ohm'):
        if c[k] < 0: raise ValueError(k)
    number(c['temperature_c'], -30, 40, 'temperature_c')
    number(c['home_lat'], -85, 85, 'home_lat')
    number(c['home_lon'], -180, 180, 'home_lon')
    return c

class Sim:
    BOOL_FAULTS = ('gnss_loss','lidar_failure','baro_failure','imu_failure',
        'compass_failure','gear_jam','lock_failure','payload_sensor_failure',
        'air_beacon_failure','cargo_beacon_failure','video_loss','autopilot_failure',
        'motor_failure','power_off','uplink_blackout','downlink_blackout')
    def __init__(self, cfg=None):
        self.c = config(cfg)
        self.rng = random.Random(self.c['seed'])
        self.t = 0.0
        self.pos = [0.0, 0.0, 0.0]
        self.vel = [0.0, 0.0, 0.0]
        self.acc = [0.0, 0.0, 0.0]
        self.att = [0.0, 0.0, 0.0]
        self.last_att = list(self.att)
        self.gyro = [0.0]*3
        self.armed = False
        self.mode = 'PREFLIGHT'
        self.reason = 'startup'
        self.target = [0.0, 0.0, self.c['safe_alt_m']]
        self.route, self.index = [], 0
        self.route_source = 'none'
        self.battery_service_required = False
        self.last_service_command = None
        self.service_status = 'Готов к работе'
        self.after_takeoff = 'HOLD'
        self.manual, self.last_manual = [0.0]*3, 0.0
        self.last_command = 0.0
        self.autopilot_heartbeat = 0.0
        self.soc, self.battery_temp = 1.0, 20.0
        self.current, self.voltage = 0.0, 16.8
        self.gear, self.gear_attempts, self.gear_retry = True, 0, 0.0
        self.lights, self.landing_light = True, False
        self.payload = self.c['payload_kg']
        self.cargo_installed = self.payload > 0
        self.lock_closed, self.empty_return_approved = True, False
        self.air_beacon, self.cargo_beacon = False, False
        self.air_beacon_period, self.next_air_beacon = 10.0, 0.0
        self.next_cargo_beacon = 0.0
        self.cargo_pos, self.cargo_vel = None, None
        self.beacon_air_v, self.beacon_cargo_v = 3.1, 3.1
        self.crashed, self.land_emergency = False, False
        self.landing_destination = 'ground'
        self.delivery_start = None
        self.delivery_prompt = 0.0
        self.replace_wait = False
        self.auto_departure = None
        self.faults = {k: False for k in self.BOOL_FAULTS}
        self.overrides = {'uplink_loss': None, 'downlink_loss': None}
        self.events = []
        self.alerted = set()
        self.last_sensors = {}
        self.sample_sensors()
        if self.c['default_route_enabled']:
            self.load_default_route()

    def load_default_route(self):
        from .routes import spiral_route
        route=spiral_route((self.c['home_lat'],self.c['home_lon']),self.c['safe_alt_m'])
        if any(math.hypot(q['x'],q['y'])>self.c['radius_m'] for q in route):
            raise ValueError('default route exceeds configured geofence')
        self.route,self.index,self.route_source=route,0,'default_omsk_spiral'
        self.event('default_route_loaded',count=len(route))

    def service_energy(self):
        if not self.route or self.index>=len(self.route):
            return self.c['reserve']+self.energy_fraction(math.hypot(*self.pos[:2]))
        q=self.route[self.index]
        d=math.hypot(q['x']-self.pos[0],q['y']-self.pos[1])+math.hypot(q['x'],q['y'])
        return self.c['reserve']+self.energy_fraction(d)

    def request_battery_service(self):
        self.battery_service_required=True
        required=self.service_energy()
        self.service_status=('Даже полной АКБ недостаточно для следующего участка и возврата с резервом: измените маршрут или параметры модели.' if required>1 else 'Недостаточно энергии для следующего участка и возврата с резервом. Замените АКБ после посадки и остановки моторов.')
        self.once('battery_service_required',index=self.index)

    def event(self, kind, **kw):
        self.events.append(dict(t=round(self.t,3), kind=kind, **kw))

    def once(self, key, **kw):
        if key not in self.alerted:
            self.alerted.add(key)
            self.event(key, **kw)

    def mode_to(self, mode, reason):
        if self.mode != mode or self.reason != reason:
            self.event('mode', old=self.mode, new=mode, reason=reason)
        self.mode, self.reason = mode, reason

    def activate_air(self, reason, period=5.0):
        was_active=self.air_beacon
        if not self.air_beacon:
            self.air_beacon = True
            self.event('air_beacon_latched', reason=reason)
            self.next_air_beacon = self.t
        self.air_beacon_period = min(self.air_beacon_period if was_active else period, period)

    def airborne(self):
        return self.pos[2] > 0.08

    def margin(self):
        d = math.hypot(*self.pos[:2])
        return self.c['link_base_margin_db'] - 20*math.log10(1+d/1000) - 8*self.c['weather']

    def video_ok(self):
        return not self.faults['video_loss'] and not self.faults['power_off'] and math.hypot(*self.pos[:2]) <= 1500

    def gnss_ok(self):
        return not self.faults['gnss_loss'] and not self.faults['power_off']

    def sample_sensors(self):
        f, r = self.faults, self.rng
        power = not f['power_off']
        gps = self.gnss_ok()
        lat = self.c['home_lat'] + self.pos[1]/111320
        lon = self.c['home_lon'] + self.pos[0]/(111320*math.cos(math.radians(self.c['home_lat'])))
        self.last_sensors = {
            'gnss': {'ok':gps, 'fix':3 if gps else 0, 'satellites':14 if gps else 0,
                     'hdop':1.0 if gps else None,
                     'lat':lat+r.gauss(0,.6/111320) if gps else None,
                     'lon':lon+r.gauss(0,.6/(111320*math.cos(math.radians(self.c['home_lat'])))) if gps else None,
                     'alt_m':self.pos[2]+r.gauss(0,.6) if gps else None},
            'baro': {'ok': power and not f['baro_failure'],
                     'alt_m':self.pos[2]+r.gauss(0,.12) if power and not f['baro_failure'] else None},
            'lidar': {'ok':power and not f['lidar_failure'] and self.pos[2]<=12,
                      'range_m':max(0,self.pos[2]+r.gauss(0,.025)) if power and not f['lidar_failure'] and self.pos[2]<=12 else None},
            'imu': {'ok':power and not f['imu_failure'],
                    'accel_body_mps2':self.specific_force() if power and not f['imu_failure'] else None,
                    'gyro_rad_s':[x+r.gauss(0,.002) for x in self.gyro] if power and not f['imu_failure'] else None},
            'compass': {'ok':power and not f['compass_failure'],
                        'heading_deg':(math.degrees(self.att[2])+r.gauss(0,.5))%360 if power and not f['compass_failure'] else None},
            'switches': {'gear_down':self.gear if power else None,
                         'gear_up':not self.gear if power else None,
                         'lock_closed':self.lock_closed and not f['lock_failure'] if power else None,
                         'cargo_present':self.cargo_installed if power and not f['payload_sensor_failure'] else None},
            'battery': {'soc':self.soc,'voltage_v':self.voltage,'current_a':self.current,
                        'temperature_c':self.battery_temp},
            'beacon_self_test': {'air_ok':not f['air_beacon_failure'], 'cargo_ok':not f['cargo_beacon_failure'],
                                 'air_v':self.beacon_air_v, 'cargo_v':self.beacon_cargo_v}
        }
        return self.last_sensors

    def specific_force(self):
        # ENU acceleration rotated into forward-right-up body axes; not an EKF/IMU model.
        roll,pitch,yaw=self.att
        cr,sr,cp,sp,cy,sy=math.cos(roll),math.sin(roll),math.cos(pitch),math.sin(pitch),math.cos(yaw),math.sin(yaw)
        R=((cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr),
           (sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr),(-sp,cp*sr,cp*cr))
        world=(self.acc[0],self.acc[1],self.acc[2]+9.81)
        return [sum(R[j][i]*world[j] for j in range(3))+self.rng.gauss(0,.02) for i in range(3)]

    def preflight(self, fresh=True):
        self.sample_sensors()
        s=self.last_sensors
        checks={
            'gnss':s['gnss']['fix']==3 and s['gnss']['satellites']>=10 and (s['gnss']['hdop'] or 99)<=1.5,
            'home_and_compass':s['compass']['ok'],
            'battery_temperature':self.battery_temp>=10,
            'battery_charge':self.soc>=.9 if fresh else self.soc>self.c['soc_land'],
            'command_margin':self.margin()>=10,
            'gear':s['switches']['gear_down'] is True,
            'lock':s['switches']['lock_closed'] is True,
            'cargo':s['switches']['cargo_present'] is True or (self.empty_return_approved and s['switches']['cargo_present'] is False),
            'lidar':s['lidar']['ok'], 'baro':s['baro']['ok'], 'imu':s['imu']['ok'],
            'lights':self.lights,
            'beacons':all((s['beacon_self_test']['air_ok'],s['beacon_self_test']['cargo_ok'],self.beacon_air_v>=2.5,self.beacon_cargo_v>=2.5)),
            'not_crashed':not self.crashed,
            'power':not self.faults['power_off'], 'motor':not self.faults['motor_failure'],
            'autopilot':not self.faults['autopilot_failure']}
        return checks

    def set_fault(self, name, value):
        if name in self.faults:
            if type(value) is not bool: raise ValueError('fault value must be boolean')
            self.faults[name]=value
        elif name in self.overrides:
            self.overrides[name]=None if value is None else number(value,0,1,name)
        elif name=='soc': self.soc=number(value,0,1,name)
        elif name=='battery_temp': self.battery_temp=number(value,-40,80,name)
        elif name in ('wind_e_mps','wind_n_mps'): self.c[name]=number(value,-20,20,name)
        elif name=='weather': self.c[name]=number(value,0,1,name)
        elif name=='temperature_c': self.c[name]=number(value,-30,40,name)
        else: raise ValueError('unknown fault/environment field')
        self.sample_sensors()
        self.event('injection', name=name, value=value)

    def release(self, emergency=False):
        if not self.cargo_installed: raise ValueError('no cargo')
        if self.faults['lock_failure']: raise ValueError('lock actuator failure')
        if not emergency and (self.armed or self.airborne()): raise ValueError('motors must be stopped on ground')
        self.cargo_pos=list(self.pos)
        self.cargo_vel=list(self.vel)
        self.cargo_installed=False
        self.payload=0.0
        self.lock_closed=True  # spring returns to closed; cargo switch remains FALSE
        self.cargo_beacon=True
        self.next_cargo_beacon=self.t
        if emergency: self.activate_air('emergency_release')
        self.event('cargo_release', emergency=emergency, position=list(self.pos))

    def land(self, reason, emergency=False, destination='ground'):
        self.land_emergency=emergency
        self.landing_destination=destination
        self.landing_light=True
        if emergency:
            self.activate_air(reason)
            self.event('forced_landing_notice', reason=reason, position=list(self.pos), before_descent=True)
        if not self.faults['gear_jam']: self.gear=True
        self.mode_to('LAND', reason)

    def rtl(self, reason):
        if not self.gnss_ok():
            self.land('rtl_without_gnss', True)
        else:
            self.target=[0.0,0.0,max(self.pos[2],self.c['safe_alt_m'])]
            self.mode_to('RTL',reason)

    def point(self, p):
        if not isinstance(p,dict): raise ValueError('waypoint must be object')
        x=number(p.get('x'),-self.c['radius_m'],self.c['radius_m'],'x')
        y=number(p.get('y'),-self.c['radius_m'],self.c['radius_m'],'y')
        z=number(p.get('z',self.c['safe_alt_m']),1,self.c['max_alt_m'],'z')
        if math.hypot(x,y)>self.c['radius_m']: raise ValueError('outside radius')
        delivery=p.get('delivery',False)
        if type(delivery) is not bool: raise ValueError('delivery must be bool')
        return dict(x=x,y=y,z=z,delivery=delivery)

    def command(self, cmd, a=None):
        a=a or {}
        if not isinstance(a,dict): raise ValueError('args must be object')
        if cmd=='HEARTBEAT': pass
        elif cmd=='STATUS':
            return {'mode':self.mode,'control':self.control_state(),**({} if self.airborne() or self.mode=='TAKEOFF' else {'preflight':self.preflight()})}
        elif self.faults['power_off'] or self.faults['autopilot_failure']:
            raise ValueError('autopilot unavailable')
        elif cmd=='ARM':
            if self.airborne() or self.mode=='TAKEOFF': raise ValueError('already flying')
            checks=self.preflight()
            if not all(checks.values()): raise ValueError('preflight: '+','.join(k for k,v in checks.items() if not v))
            self.armed=True
            self.mode_to('ARMED','operator')
        elif cmd=='DISARM':
            if self.airborne() or self.mode=='TAKEOFF': raise ValueError('disarm denied in air')
            self.armed=False
            self.mode_to('PREFLIGHT','operator')
        elif cmd=='DEFAULT_ROUTE':
            if self.airborne() or self.armed: raise ValueError('ground disarmed only')
            self.load_default_route()
        elif cmd=='START':
            if self.battery_service_required:
                raise ValueError('replace battery after landing before mission resume')
            if self.route and self.soc<self.service_energy():
                self.request_battery_service()
                raise ValueError('insufficient energy for next leg and return; replace battery or edit route')
            if not self.route or self.index>=len(self.route): raise ValueError('empty route')
            if self.mode in ('LAND','RTL','UNCONTROLLED','CRASHED') or self.land_emergency:
                raise ValueError('mission unavailable in current mode')
            if not self.gnss_ok(): raise ValueError('GNSS unavailable')
            if self.airborne() or self.mode=='TAKEOFF':
                if not self.armed: raise ValueError('must be flying')
                if self.mode=='TAKEOFF': self.after_takeoff='AUTO'
                elif self.mode!='AUTO': self.mode_to('AUTO','operator')
            else:
                if not self.armed: raise ValueError('arm on ground first')
                checks=self.preflight(fresh=False)
                if not all(checks.values()): raise ValueError('preflight: '+','.join(k for k,v in checks.items() if not v))
                z=number(a.get('alt',self.c['safe_alt_m']),1,self.c['max_alt_m'],'alt')
                self.target=[self.pos[0],self.pos[1],z]
                self.after_takeoff='AUTO'
                self.mode_to('TAKEOFF','operator')
        elif cmd=='TAKEOFF':
            if not self.armed or self.airborne() or self.mode=='TAKEOFF': raise ValueError('arm on ground first')
            if not all(self.preflight(fresh=False).values()): raise ValueError('preflight failed')
            z=number(a.get('alt',self.c['safe_alt_m']),1,self.c['max_alt_m'],'alt')
            self.target=[self.pos[0],self.pos[1],z]
            self.after_takeoff='HOLD'
            self.mode_to('TAKEOFF','operator')
        elif cmd=='MISSION':
            pts=a.get('points')
            if not isinstance(pts,list) or not 1<=len(pts)<=256: raise ValueError('1..256 points required')
            if self.mode in ('LAND','RTL','UNCONTROLLED','CRASHED') or self.land_emergency:
                raise ValueError('mission unavailable in current mode')
            route=[self.point(p) for p in pts]
            self.route=route
            self.route_source='operator'
            self.index=0
            if self.airborne() and self.mode=='AUTO':
                self.target=list(self.pos)
                self.mode_to('HOLD','mission_updated')
            if self.mode=='TAKEOFF': self.after_takeoff='HOLD'
        elif cmd in ('GOTO','HOLD','RTL','LAND','MANUAL'):
            if not self.armed or not self.airborne(): raise ValueError('must be flying')
            if cmd=='GOTO':
                if not self.gnss_ok(): raise ValueError('GNSS unavailable')
                p=self.point(a)
                self.target=[p['x'],p['y'],p['z']]
                self.mode_to('GOTO','operator')
            elif cmd=='HOLD':
                if not self.gnss_ok(): raise ValueError('GNSS unavailable')
                self.target=list(self.pos)
                self.mode_to('HOLD','operator')
            elif cmd=='RTL': self.rtl('operator')
            elif cmd=='LAND': self.land('operator')
            else:
                if not self.video_ok(): raise ValueError('manual requires video within 1500 m')
                self.manual=[number(a.get(k,0),-10,10,k) for k in ('vx','vy','vz')]
                self.last_manual=self.t
                self.mode_to('MANUAL','operator')
        elif cmd=='GEAR':
            down=a.get('down',True)
            if type(down) is not bool: raise ValueError('down must be bool')
            if not down and self.mode=='LAND': raise ValueError('gear retraction denied during landing')
            if not down and self.pos[2]<2: raise ValueError('cannot retract near ground')
            if self.faults['gear_jam']: raise ValueError('gear jammed')
            self.gear=down
        elif cmd=='LIGHTS':
            if type(a.get('on')) is not bool: raise ValueError('on must be bool')
            self.lights=a['on']
        elif cmd=='RELEASE': self.release(False)
        elif cmd=='EMERGENCY_RELEASE':
            if a.get('confirm')!='SIMULATION_ONLY': raise ValueError('explicit SIMULATION_ONLY confirmation required')
            self.release(True)
        elif cmd=='LOAD_PAYLOAD':
            if self.armed or self.airborne(): raise ValueError('motors must be stopped')
            mass=number(a.get('mass_kg',1),.01,1,'mass_kg')
            if mass+self.c['empty_mass_kg']>3: raise ValueError('mass exceeds 3 kg')
            self.payload,self.cargo_installed,self.lock_closed=mass,True,True
            self.empty_return_approved=False
        elif cmd=='APPROVE_EMPTY_RETURN':
            if self.armed or self.airborne() or self.cargo_installed: raise ValueError('empty and disarmed on ground required')
            self.empty_return_approved=True
        elif cmd=='BATTERY_DECISION':
            if self.mode!='DELIVERY': raise ValueError('not in delivery')
            if a.get('replace') is True:
                self.replace_wait=True
                self.auto_departure=None
                self.event('battery_replacement_wait')
            elif a.get('replace') is False:
                self.schedule_departure()
            else: raise ValueError('replace must be boolean')
        elif cmd=='BATTERY_REPLACE':
            if self.armed or self.airborne(): raise ValueError('motors must be stopped')
            temp=number(a.get('temperature_c',20),10,45,'temperature_c')
            self.soc,self.battery_temp=1.0,temp
            self.battery_service_required=False
            self.land_emergency=False
            self.alerted.discard('battery_service_required')
            self.service_status='АКБ заменена. Повторите проверку, разрешите моторы и продолжите миссию.'
            self.replace_wait=True
            self.auto_departure=None
            self.mode_to('PREFLIGHT','battery_replaced_manual_start_required')
        elif cmd=='RESET_BEACONS':
            if self.armed or self.airborne(): raise ValueError('ground disarmed only')
            self.air_beacon=False
            if not self.cargo_beacon or self.cargo_pos is None or self.cargo_pos[2]<=0: self.cargo_beacon=False
            self.air_beacon_period=10.0
        else: raise ValueError('unsupported command')
        if cmd not in ('STATUS',): self.last_command=self.t
        if cmd not in ('HEARTBEAT','STATUS'): self.last_service_command={'command':cmd,'status':'accepted','t':self.t}
        self.event('command', command=cmd, args=a)
        return {'accepted':True,'mode':self.mode}

    def energy_fraction(self, distance):
        headwind=math.hypot(self.c['wind_e_mps'],self.c['wind_n_mps'])
        speed=max(2,self.c['cruise_mps']-headwind)
        power=self.c['hover_power_w']*((self.c['empty_mass_kg']+self.payload)/3)**1.5+80
        return power*(distance/speed+90)/(self.c['nominal_voltage']*self.c['battery_ah']*3600)

    def schedule_departure(self):
        if self.replace_wait: return
        remaining=math.hypot(*self.pos[:2])
        prev=list(self.pos)
        for p in self.route[self.index+1:]:
            remaining+=math.hypot(p['x']-prev[0],p['y']-prev[1])
            prev=[p['x'],p['y'],p['z']]
        if self.index+1<len(self.route): remaining+=math.hypot(prev[0],prev[1])
        onward=self.index+1<len(self.route) and self.soc>=self.c['reserve']+self.energy_fraction(remaining)
        dest='AUTO' if onward else 'RTL'
        if self.soc<self.c['reserve']+self.energy_fraction(math.hypot(*self.pos[:2])):
            self.replace_wait=True
            self.event('departure_blocked',reason='insufficient_energy_even_for_return')
            return
        checks=self.preflight(fresh=False)
        if not all(checks.values()):
            self.replace_wait=True
            self.event('departure_blocked',reason='preflight',checks=checks)
            return
        self.auto_departure=(self.t+5,dest)
        self.event('audible_and_light_warning', before_start_s=5, next_mode=dest)

    def safety(self):
        f=self.faults
        if not f['autopilot_failure'] and not f['power_off']: self.autopilot_heartbeat=self.t
        if self.t-self.autopilot_heartbeat>10: self.activate_air('independent_autopilot_timeout')
        if self.voltage<11.5: self.activate_air('independent_undervoltage')
        if self.route and (self.mode=='AUTO' or (self.mode=='TAKEOFF' and self.after_takeoff=='AUTO')) and self.soc<max(self.c['soc_rtl'],self.service_energy()):
            self.request_battery_service()
            if self.airborne() and self.mode not in ('RTL','LAND'): self.rtl('battery_service_required')
        if self.route and self.soc<=self.c['soc_rtl']:
            self.request_battery_service()
        if not self.airborne(): return
        if f['motor_failure'] or f['power_off'] or f['autopilot_failure']:
            if f['motor_failure']: self.activate_air('critical_failure')
            self.mode_to('UNCONTROLLED','critical_failure')
            if f['motor_failure'] and self.cargo_installed:
                try: self.release(True)
                except ValueError: self.once('emergency_release_failed')
            return
        # Emergency precedence cannot be overwritten by link loss or 30% RTL.
        if self.soc<=self.c['soc_land']:
            if self.mode!='LAND' or not self.land_emergency: self.land('critical_battery',True)
            return
        if not self.gnss_ok():
            if self.mode!='LAND' or not self.land_emergency: self.land('gnss_loss',True)
            return
        if f['imu_failure'] or f['compass_failure'] or f['baro_failure']:
            if self.mode!='LAND' or not self.land_emergency: self.land('sensor_failure',True)
            return
        if self.mode=='LAND' and self.land_emergency: return
        if self.t-self.last_command>self.c['command_timeout_s']:
            self.activate_air('command_timeout',10)
            if self.mode not in ('RTL','LAND'): self.rtl('command_timeout')
        elif self.soc<=self.c['soc_rtl'] and self.mode not in ('RTL','LAND'):
            self.rtl('low_battery')
        if self.battery_temp<5: self.activate_air('cold_battery_risk',30)
        if math.hypot(*self.pos[:2])>self.c['radius_m']: self.activate_air('outside_radius',30)
        if self.mode=='RTL' and math.hypot(self.c['wind_e_mps'],self.c['wind_n_mps'])>self.c['cruise_mps']*.8:
            self.activate_air('weather_return_risk',30)
        if not self.video_ok(): self.once('video_unavailable')
        else: self.alerted.discard('video_unavailable')
        if self.mode=='MANUAL' and (self.t-self.last_manual>self.c['manual_lease_s']):
            self.target=list(self.pos)
            self.mode_to('HOLD','manual_setpoint_lease_expired')

    def desired_velocity(self):
        if self.mode=='UNCONTROLLED': return None
        if not self.armed: return [0.0]*3
        if self.mode=='MANUAL': return list(self.manual)
        if self.mode=='ARMED': return [0.0]*3
        target=list(self.target)
        if self.mode=='AUTO':
            if self.index>=len(self.route): self.rtl('mission_complete'); return [0.0]*3
            p=self.route[self.index]
            target=[p['x'],p['y'],p['z']]
        if self.mode=='RTL':
            if self.pos[2]<self.target[2]-.6: target=[self.pos[0],self.pos[1],self.target[2]]
            elif math.hypot(*self.pos[:2])<.7:
                self.land('home',destination='home')
                return [0.0]*3
            else: target=list(self.target)
        if self.mode=='LAND':
            if not self.gear and not self.land_emergency:
                if self.t>=self.gear_retry and self.gear_attempts<2:
                    self.gear_attempts+=1; self.gear_retry=self.t+3
                    if not self.faults['gear_jam']: self.gear=True
                    self.event('gear_retry',attempt=self.gear_attempts)
                self.once('gear_not_deployed_hold')
                return [0.0]*3
            rate=self.c['descent_mps']
            if self.faults['lidar_failure']: rate=min(rate,.25); self.once('lidar_fallback')
            # No GNSS: no horizontal position hold. Drift is an explicit simplification.
            drift=[self.c['wind_e_mps']*.15,self.c['wind_n_mps']*.15] if not self.gnss_ok() else [0.0,0.0]
            return drift+[-rate]
        delta=[target[i]-self.pos[i] for i in range(3)]
        if math.sqrt(sum(x*x for x in delta))<.6:
            if self.mode=='TAKEOFF':
                self.mode_to(self.after_takeoff,'takeoff_complete')
                self.target=list(self.pos)
            elif self.mode=='GOTO': self.mode_to('HOLD','goto_complete')
            elif self.mode=='AUTO':
                if self.route[self.index]['delivery']:
                    self.land('delivery',destination='delivery')
                else: self.index+=1
        v=[clamp(x*.8,-self.c['cruise_mps'],self.c['cruise_mps']) for x in delta[:2]]
        speed=math.hypot(*v)
        if speed>self.c['cruise_mps']: v=[x*self.c['cruise_mps']/speed for x in v]
        # Airspeed limit plus wind; ideal outer loop compensates within this limit.
        air=[v[0]-self.c['wind_e_mps'],v[1]-self.c['wind_n_mps']]
        n=math.hypot(*air)
        if n>self.c['cruise_mps']: air=[x*self.c['cruise_mps']/n for x in air]
        v=[air[0]+self.c['wind_e_mps'],air[1]+self.c['wind_n_mps']]
        return v+[clamp(delta[2]*.8,-self.c['descent_mps'],self.c['climb_mps'])]

    def step(self, dt=None):
        dt=self.c['dt'] if dt is None else dt
        self.t+=dt
        self.before_step(dt)
        self.safety()
        wanted=self.desired_velocity()
        self.integrate_motion(wanted,dt)
        if self.cargo_pos is not None and self.cargo_pos[2]>0:
            self.cargo_vel[2]-=9.81*dt
            for i in range(3): self.cargo_pos[i]+=self.cargo_vel[i]*dt
            if self.cargo_pos[2]<=0: self.cargo_pos[2]=0; self.cargo_vel=[0.0]*3
        self.update_power(dt)
        if self.mode=='DELIVERY' and not self.replace_wait:
            if self.t>=self.delivery_prompt and self.auto_departure is None:
                self.event('battery_replacement_question',remaining_s=max(0,20-(self.t-self.delivery_start)))
                self.delivery_prompt=self.t+2.5
            if self.auto_departure is None and self.t-self.delivery_start>=20: self.schedule_departure()
            if self.auto_departure and self.t>=self.auto_departure[0]:
                dest=self.auto_departure[1]
                self.auto_departure=None
                if not all(self.preflight(fresh=False).values()): self.replace_wait=True; self.event('departure_blocked',reason='final_preflight')
                else:
                    self.armed=True
                    if dest=='AUTO': self.index+=1
                    self.after_takeoff=dest
                    self.target=[self.pos[0],self.pos[1],self.c['safe_alt_m']]
                    self.mode_to('TAKEOFF','automatic_departure')
        if self.air_beacon and not self.faults['air_beacon_failure'] and self.t>=self.next_air_beacon:
            self.event('independent_beacon', beacon='aircraft',position=list(self.pos),battery_v=self.beacon_air_v)
            self.next_air_beacon=self.t+self.air_beacon_period
            self.beacon_air_v=max(0,self.beacon_air_v-.00001)
        if self.cargo_beacon and not self.faults['cargo_beacon_failure'] and self.t>=self.next_cargo_beacon:
            self.event('independent_beacon',beacon='cargo',position=self.cargo_pos,battery_v=self.beacon_cargo_v)
            self.next_cargo_beacon=self.t+5
            self.beacon_cargo_v=max(0,self.beacon_cargo_v-.00001)
        self.sample_sensors()

    def control_state(self):
        flying=self.airborne() or self.mode=='TAKEOFF'
        blocked=self.faults['power_off'] or self.faults['autopilot_failure']
        checks=self.preflight(fresh=not self.armed) if not flying else None
        ready=checks is not None and all(checks.values())
        landing=self.mode in ('LAND','RTL','UNCONTROLLED','CRASHED') or self.land_emergency
        route_ok=bool(self.route) and self.index<len(self.route)
        can={
            'STATUS':True,'ARM':not flying and not self.armed and ready,
            'DISARM':not flying and self.armed,'TAKEOFF':not flying and self.armed and ready,
            'START':route_ok and not self.battery_service_required and not landing and self.gnss_ok() and self.armed and (flying or ready),
            'MISSION':not landing,
            'HOLD':flying and self.armed and self.gnss_ok(),
            'GOTO':flying and self.armed and self.gnss_ok(),
            'RTL':flying and self.armed and self.gnss_ok(),
            'LAND':flying and self.armed,
            'GEAR_DOWN':not self.faults['gear_jam'],
            'GEAR_UP':self.pos[2]>=2 and not self.faults['gear_jam'] and self.mode!='LAND'}
        reasons={}
        for key,ok in can.items():
            if blocked and key!='STATUS':can[key]=False;reasons[key]='autopilot unavailable'
            elif not ok:
                if key=='START':reasons[key]='empty route' if not route_ok else ('mission unavailable in current mode' if landing else ('GNSS unavailable' if not self.gnss_ok() else ('arm on ground first' if not self.armed else 'preflight failed')))
                elif key in ('GEAR_UP','GEAR_DOWN'):reasons[key]='gear jammed' if self.faults['gear_jam'] else ('gear retraction denied during landing' if self.mode=='LAND' else 'cannot retract near ground')
                elif key in ('ARM','TAKEOFF'):reasons[key]='already flying' if flying else ('already armed' if key=='ARM' and self.armed else ('arm on ground first' if not self.armed and key=='TAKEOFF' else 'preflight failed'))
                elif key=='MISSION':reasons[key]='mission unavailable in current mode'
                else:reasons[key]='must be flying' if not flying else 'unavailable in current mode'
        return {'airborne':flying,'gear_jammed':self.faults['gear_jam'],'available':can,'disabled_reasons':reasons,'ground_checks':checks,
                'mission':{'count':len(self.route),'index':self.index,'active':self.mode=='AUTO','queued':self.mode=='TAKEOFF' and self.after_takeoff=='AUTO'}}

    def flight_instruments(self):
        est=getattr(self,'est',None)
        vel=est.vel if est else self.vel
        att=est.att if est else self.att
        pos=est.pos if est else self.pos
        air=[self.vel[0]-self.c['wind_e_mps'],self.vel[1]-self.c['wind_n_mps'],self.vel[2]]
        sens=self.last_sensors
        return {'roll_deg':math.degrees(att[0]),'pitch_deg':math.degrees(att[1]),
                'altitude_m':max(0.,pos[2]),'vertical_speed_mps':vel[2],
                'airspeed_mps':math.sqrt(sum(v*v for v in air)),
                'groundspeed_mps':math.hypot(vel[0],vel[1]),
                'attitude_valid':sens.get('imu',{}).get('ok',False),
                'altitude_valid':any(sens.get(k,{}).get('ok',False) for k in ('baro','gnss','lidar')),
                'airspeed_source':'model_relative_to_wind_not_pitot',
                'soc_warn':self.c['soc_rtl'],'soc_critical':self.c['soc_land']}

    def telemetry(self, debug=False):
        rpm=round(5000*math.sqrt((self.c['empty_mass_kg']+self.payload)/3)) if self.armed else 0
        data={'t':round(self.t,3),'reference':{'lat':self.c['home_lat'],'lon':self.c['home_lon']},'simulation_only':True,'mode':self.mode,'reason':self.reason,
              'route_info':{'source':self.route_source,'index':self.index,'count':len(self.route)},
              'operator_route':self.route if self.route_source=='operator' else [],
              'service':{'battery_required':self.battery_service_required,'message':self.service_status,'last_command':self.last_service_command,'next_leg_required_soc':self.service_energy() if self.route else None},
              'radio_bands':[
                  {'band':str(self.c['command_band_mhz'])+' МГц · команды','margin_db':self.margin(),'rssi_dbm':-110+self.margin(),'available':not self.faults['uplink_blackout'] and not self.faults['power_off'],'model':True},
                  {'band':str(self.c['backup_band_mhz'])+' МГц · резерв','rssi_dbm':-100+self.margin()-5,'available':not self.faults['power_off'],'model':True},
                  {'band':str(self.c['video_band_mhz'])+' МГц · видео','rssi_dbm':-90+20-20*math.log10(1+math.hypot(*self.pos[:2])/100)-8*self.c['weather'],'available':self.video_ok(),'model':True},
                  {'band':str(self.c['beacon_band_mhz'])+' МГц · маяк','rssi_dbm':-115+self.margin()+5 if self.air_beacon else None,'available':self.air_beacon,'model':True}],
              'armed':self.armed,'sensors':self.last_sensors,'control':self.control_state(),'instruments':self.flight_instruments(),
              'attitude_rad':self.att,'velocity_enu_mps':list(self.vel),
              'link':{'margin_db':self.margin(),'command_age_s':self.t-self.last_command,'video_ok':self.video_ok()},
              'actuators':{'gear_down':self.gear,'lights':self.lights,'landing_light':self.landing_light,
                           'lock_closed':self.lock_closed,'motor_rpm_illustrative':[0 if self.faults['motor_failure'] and i==0 else rpm for i in range(4)]},
              'beacons':{'aircraft':self.air_beacon,'cargo':self.cargo_beacon},
              'delivery':{'replacement_wait':self.replace_wait,'auto_departure':self.auto_departure}}
        if debug: data['truth']={'position_enu_m':list(self.pos),'faults':dict(self.faults),'cargo_position':self.cargo_pos}
        return data

    def before_step(self,dt):
        pass

    def integrate_motion(self,wanted,dt):
        old=list(self.vel)
        if wanted is None:
            self.vel[0]*=max(0,1-.1*dt); self.vel[1]*=max(0,1-.1*dt)
            self.vel[2]-=9.81*dt
        else:
            for i in range(3): self.vel[i]+=clamp((wanted[i]-self.vel[i])*2,-3,3)*dt
        for i in range(3): self.pos[i]+=self.vel[i]*dt
        self.pos[2]=min(self.pos[2],self.c['max_alt_m'])
        if self.pos[2]>=self.c['max_alt_m']: self.vel[2]=min(0,self.vel[2])
        if self.pos[2]<=0:
            impact=abs(self.vel[2]); self.pos[2]=0; self.vel=[0.0]*3
            if impact>2 or self.mode=='UNCONTROLLED':
                self.crashed=True; self.activate_air('impact'); self.mode_to('CRASHED','impact')
            elif self.mode=='LAND':
                self.mode_to('DELIVERY' if self.landing_destination=='delivery' else 'LANDED','touchdown')
                self.event('motors_stopped',destination=self.landing_destination)
                if self.mode=='DELIVERY':
                    self.delivery_start=self.t; self.delivery_prompt=self.t; self.replace_wait=False
            if self.mode in ('DELIVERY','LANDED','CRASHED'): self.armed=False
        self.acc=[(self.vel[i]-old[i])/dt for i in range(3)]
        if self.armed:
            self.att=[clamp(-self.acc[1]/9.81,-.5,.5),clamp(self.acc[0]/9.81,-.5,.5),self.att[2]]
        else: self.att=[0.0,0.0,self.att[2]]
        self.gyro=[(self.att[i]-self.last_att[i])/dt for i in range(3)]
        self.last_att=list(self.att)

    def update_power(self,dt):
        mass=self.c['empty_mass_kg']+self.payload
        power=8.0
        if self.armed and self.mode!='UNCONTROLLED':
            power+=self.c['hover_power_w']*(mass/3)**1.5+0.35*math.hypot(*self.vel[:2])**2+max(0,self.vel[2])*mass*9.81/0.6
        if self.faults['power_off']: power=0.0
        effective=clamp(1-max(0,10-self.battery_temp)*.012,.45,1)
        self.soc=max(0,self.soc-power*dt/(self.c['battery_ah']*self.c['nominal_voltage']*3600*effective))
        ocv=12+4.8*self.soc
        resistance=self.c['internal_resistance_ohm']*(1+max(0,15-self.battery_temp)*.04)
        self.current=power/max(10,self.voltage)
        self.voltage=0.0 if self.faults['power_off'] else max(0,ocv-self.current*resistance)
        self.battery_temp+=(self.c['temperature_c']-self.battery_temp)*dt/900+self.current**2*resistance*dt/5000
