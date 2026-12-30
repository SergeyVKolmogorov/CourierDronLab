import json,math,socket,tempfile,threading,time,unittest
from fpvlab.model import Sim,config
from fpvlab.link import Link
from fpvlab.server import Server,dumps,loads
from fpvlab.client import Client

class ModelTests(unittest.TestCase):
    def fly(self,height=20):
        s=Sim();s.command('ARM');s.pos=[50.,0.,float(height)];s.target=list(s.pos);s.command('HOLD');return s
    def advance(self,s,seconds,heartbeat=False):
        for i in range(round(seconds/s.c['dt'])):
            if heartbeat and i%10==0:s.command('HEARTBEAT')
            s.step()
    def test_default_preflight(self):self.assertTrue(all(Sim().preflight().values()))
    def test_mass_limit(self):
        with self.assertRaises(ValueError):Sim({'empty_mass_kg':2.5})
    def test_numeric_validation(self):
        for value in [float('nan'),float('inf'),True,'bad']:
            with self.assertRaises(ValueError):Sim({'dt':value})
    def test_cold_preflight(self):
        s=Sim();s.set_fault('battery_temp',0)
        with self.assertRaises(ValueError):s.command('ARM')
    def test_low_charge_preflight(self):
        s=Sim();s.set_fault('soc',.89)
        with self.assertRaises(ValueError):s.command('ARM')
    def test_bad_gnss_preflight(self):
        s=Sim();s.set_fault('gnss_loss',True)
        with self.assertRaises(ValueError):s.command('ARM')
    def test_payload_sensor_preflight(self):
        s=Sim();s.set_fault('payload_sensor_failure',True)
        with self.assertRaises(ValueError):s.command('ARM')
    def test_geofence_command(self):
        s=self.fly()
        with self.assertRaises(ValueError):s.command('GOTO',{'x':6000,'y':6000})
    def test_manual_video_gate(self):
        s=self.fly();s.pos[0]=1600
        with self.assertRaises(ValueError):s.command('MANUAL',{'vx':1})
    def test_manual_lease(self):
        s=self.fly();s.command('MANUAL',{'vx':1});self.advance(s,2.2)
        self.assertEqual(s.mode,'HOLD')
    def test_video_loss_independent(self):
        s=self.fly();s.set_fault('video_loss',True);self.advance(s,2,True)
        self.assertEqual(s.mode,'HOLD');self.assertFalse(s.air_beacon)
    def test_command_timeout_strictly_greater_60(self):
        s=self.fly(100);s.t=60.;s.safety();self.assertEqual(s.mode,'HOLD')
        s.t=60.01;s.safety();self.assertEqual(s.mode,'RTL');self.assertTrue(s.air_beacon)
        self.assertEqual(s.air_beacon_period,10)
    def test_heartbeat_resets_timeout(self):
        s=self.fly(100);self.advance(s,65,True);self.assertEqual(s.mode,'HOLD')
    def test_low_soc_rtl(self):
        s=self.fly();s.set_fault('soc',.29);s.step();self.assertEqual(s.mode,'RTL')
    def test_critical_soc_precedes_link_loss(self):
        s=self.fly();s.set_fault('soc',.19);s.t=70;s.step()
        self.assertEqual(s.mode,'LAND');self.assertEqual(s.reason,'critical_battery')
    def test_gnss_loss_lands_not_rtl(self):
        s=self.fly();s.set_fault('gnss_loss',True);s.step()
        self.assertEqual(s.mode,'LAND');self.assertTrue(s.air_beacon)
    def test_notice_before_descent(self):
        s=self.fly();s.set_fault('soc',.19);s.step()
        notices=[e for e in s.events if e['kind']=='forced_landing_notice']
        self.assertTrue(notices[0]['before_descent']);self.assertEqual(notices[0]['position'][2],20)
    def test_lidar_fallback(self):
        s=self.fly(5);s.set_fault('lidar_failure',True);s.command('LAND');self.advance(s,2,True)
        self.assertEqual(s.mode,'LAND');self.assertGreater(s.pos[2],0)
    def test_gear_jam_hold(self):
        s=self.fly(5);s.command('GEAR',{'down':False});s.set_fault('gear_jam',True);s.command('LAND')
        self.advance(s,8,True);self.assertAlmostEqual(s.pos[2],5,places=4);self.assertEqual(s.gear_attempts,2)
    def test_release_only_ground(self):
        s=self.fly()
        with self.assertRaises(ValueError):s.command('RELEASE')
    def test_normal_release_beacons(self):
        s=Sim();s.command('RELEASE');self.assertTrue(s.cargo_beacon);self.assertFalse(s.air_beacon)
    def test_sim_emergency_release_confirmation(self):
        s=self.fly()
        with self.assertRaises(ValueError):s.command('EMERGENCY_RELEASE')
        s.command('EMERGENCY_RELEASE',{'confirm':'SIMULATION_ONLY'});self.assertTrue(s.air_beacon);self.assertTrue(s.cargo_beacon)
    def test_beacon_latched(self):
        s=self.fly();s.command('EMERGENCY_RELEASE',{'confirm':'SIMULATION_ONLY'});s.command('HOLD');s.step()
        self.assertTrue(s.air_beacon)
        with self.assertRaises(ValueError):s.command('RESET_BEACONS')
    def test_independent_autopilot_beacon(self):
        s=self.fly(100);s.set_fault('autopilot_failure',True);self.advance(s,10.1)
        self.assertTrue(s.air_beacon)
    def test_motor_failure_not_recoverable_hover(self):
        s=self.fly();s.set_fault('motor_failure',True);s.step()
        self.assertEqual(s.mode,'UNCONTROLLED');self.assertFalse(s.cargo_installed)
    def test_power_off_telemetry_no_nan(self):
        s=self.fly();s.set_fault('power_off',True);s.step();json.dumps(s.telemetry(True),allow_nan=False)
    def test_empty_requires_approval(self):
        s=Sim();s.command('RELEASE');self.assertFalse(s.preflight()['cargo'])
        s.command('APPROVE_EMPTY_RETURN');self.assertTrue(s.preflight()['cargo'])
    def test_battery_change_ground_only(self):
        s=self.fly()
        with self.assertRaises(ValueError):s.command('BATTERY_REPLACE')
    def test_battery_change_requires_manual_arm(self):
        s=Sim();s.command('BATTERY_REPLACE');self.assertEqual(s.mode,'PREFLIGHT');self.assertFalse(s.armed)
    def test_delivery_battery_timer(self):
        s=Sim();s.mode='DELIVERY';s.delivery_start=0;s.pos=[10,0,0]
        self.advance(s,20.1,True);self.assertIsNotNone(s.auto_departure);self.assertFalse(s.armed)
        self.advance(s,5.2,True);self.assertTrue(s.armed)
    def test_delivery_replacement_pauses(self):
        s=Sim();s.mode='DELIVERY';s.delivery_start=0;s.command('BATTERY_DECISION',{'replace':True})
        self.advance(s,30,True);self.assertFalse(s.armed);self.assertIsNone(s.auto_departure)
    def test_deterministic_seed(self):
        a,b=Sim(),Sim()
        for _ in range(20):a.step();b.step()
        self.assertEqual(a.telemetry(True),b.telemetry(True))
    def test_energy_increases_with_distance(self):
        s=Sim();self.assertLess(s.energy_fraction(100),s.energy_fraction(1000))
    def test_beacon_period_escalation(self):
        s=Sim();s.activate_air('risk',30);self.assertEqual(s.air_beacon_period,30)
        s.activate_air('critical',5);self.assertEqual(s.air_beacon_period,5)
    def test_telemetry_finite(self):
        s=self.fly()
        for _ in range(100):s.step();json.dumps(s.telemetry(True),allow_nan=False)

class LinkTests(unittest.TestCase):
    def test_one_way_blackout(self):
        s=Sim({'link_loss':0,'link_jitter_s':0,'link_latency_s':0});l=Link(s)
        s.set_fault('uplink_blackout',True);l.offer('up','a',1);l.offer('down','b',1)
        self.assertEqual(list(l.ready()),[('down','b',1)])
    def test_queue_bound(self):
        s=Sim({'link_queue_limit':1,'link_loss':0});l=Link(s)
        l.offer('up','a',1);l.offer('down','b',1);self.assertEqual(len(l.q),1)
        self.assertEqual(l.stats['down']['overflow'],1)
    def test_total_loss_override(self):
        s=Sim();s.set_fault('downlink_loss',1);l=Link(s);l.offer('down','a',1)
        self.assertEqual(l.stats['down']['dropped'],1)
    def test_expiration(self):
        s=Sim({'link_loss':0,'link_latency_s':1,'link_jitter_s':0});l=Link(s)
        l.offer('up','a',1,ttl=.1);s.t=2;self.assertEqual(list(l.ready()),[])
        self.assertEqual(l.stats['up']['expired'],1)

class ProtocolTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory()
        self.s=Server({'link_loss':0,'link_jitter_s':0,'link_latency_s':0},port=0,log_dir=self.tmp.name,backend='simple')
        self.addr=('127.0.0.1',49999)
        self.s.peers[self.addr]={'client':'unit','role':'controller','seq':-1,'seen':time.monotonic()}
    def tearDown(self):self.s.close();self.tmp.cleanup()
    def msg(self,cmd,args=None,**kw):
        v=dict(v=1,kind='command',epoch=self.s.epoch,client='unit',id='one',seq=1,command=cmd,args=args or {},expires=5)
        v.update(kw);return v
    def test_duplicate_does_not_release_twice(self):
        m=self.msg('RELEASE');self.s.process(m,self.addr);self.s.process(m,self.addr)
        events=[e for e in self.s.sim.events if e['kind']=='cargo_release'];self.assertEqual(len(events),1)
        self.assertTrue(self.s.cache[('unit','one')]['ok'])
    def test_expired_command(self):
        self.s.process(self.msg('ARM',expires=-1),self.addr);self.assertFalse(self.s.sim.armed)
    def test_stale_sequence(self):
        self.s.process(self.msg('LIGHTS',{'on':False}),self.addr)
        self.s.process(self.msg('LIGHTS',{'on':True},id='two',seq=1),self.addr)
        self.assertFalse(self.s.sim.lights)
    def test_nonfinite_json_rejected(self):
        with self.assertRaises(ValueError):loads(b'{"x":NaN}')
    def test_unknown_fault_rejected(self):
        self.s.process(self.msg('INJECT',{'name':'unknown','value':True}),self.addr)
        self.assertFalse(self.s.cache[('unit','one')]['ok'])
    def test_udp_client_server(self):
        self.s.peers.clear();stop=threading.Event();errors=[]
        def work():
            try:
                while not stop.is_set():self.s.tick();time.sleep(.01)
            except Exception as e:errors.append(repr(e))
        t=threading.Thread(target=work);t.start();c=Client(self.s.port)
        try:
            end=time.monotonic()+3
            while c.epoch is None and time.monotonic()<end:time.sleep(.01)
            self.assertIsNotNone(c.epoch)
            cid=c.command('ARM');end=time.monotonic()+3
            while cid not in c.acks and time.monotonic()<end:time.sleep(.01)
            self.assertTrue(c.acks[cid]['ok']);self.assertTrue(self.s.sim.armed)
            self.assertFalse(errors)
        finally:c.close();stop.set();t.join(2)

if __name__=='__main__':unittest.main()
