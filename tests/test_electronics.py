import math,json,unittest,tempfile
from fpvlab.electronics import ubx,unubx,tfmini,untfmini,Board
from fpvlab.electronic_sim import ElectronicSim
from fpvlab.server import Server

class ElectronicsTests(unittest.TestCase):
    def run_sim(self,s,sec,heartbeat=True):
        for k in range(round(sec/s.c['dt'])):
            if heartbeat and k%10==0:s.command('HEARTBEAT')
            s.step()
    def fly(self,sec=12):
        s=ElectronicSim();s.command('ARM');s.command('TAKEOFF',{'alt':5});self.run_sim(s,sec);return s
    def test_ubx_roundtrip(self):
        x=bytes(range(92));self.assertEqual(unubx(ubx(x)),x)
    def test_ubx_bad_checksum(self):
        x=bytearray(ubx(b'abc'));x[-1]^=1
        with self.assertRaises(ValueError):unubx(bytes(x))
    def test_tfmini_roundtrip(self):self.assertAlmostEqual(untfmini(tfmini(4.56)),4.56)
    def test_tfmini_bad_checksum(self):
        x=bytearray(tfmini(2));x[4]^=1
        with self.assertRaises(ValueError):untfmini(bytes(x))
    def test_preflight(self):self.assertTrue(all(ElectronicSim().preflight().values()))
    def test_finite_telemetry(self):
        s=self.fly();json.dumps(s.telemetry(),allow_nan=False)
    def test_takeoff_hold(self):
        s=self.fly();self.assertEqual(s.mode,'HOLD');self.assertAlmostEqual(s.pos[2],5,delta=.9)
    def test_goto(self):
        s=self.fly();s.command('GOTO',{'x':12,'y':5,'z':5});self.run_sim(s,20)
        self.assertEqual(s.mode,'HOLD');self.assertLess(math.dist(s.pos,[12,5,5]),1)
    def test_gnss_uart_loss(self):
        s=self.fly();s.set_fault('gnss_uart_cut',True);self.run_sim(s,1)
        self.assertEqual(s.mode,'LAND');self.assertTrue(s.air_beacon)
    def test_i2c_stuck(self):
        s=self.fly();s.set_fault('i2c_stuck',True);self.run_sim(s,.5)
        self.assertEqual(s.mode,'LAND');self.assertGreater(s.board.bus.errors['baro'],0)
    def test_spi_stuck(self):
        s=self.fly();s.set_fault('spi_stuck',True);self.run_sim(s,.25)
        self.assertEqual(s.mode,'LAND');self.assertGreater(s.board.bus.errors['imu'],0)
    def test_brownout(self):
        s=self.fly();s.set_fault('bec_5v_failure',True);self.run_sim(s,.15)
        self.assertTrue(s.board.brownout);self.assertEqual(s.mode,'UNCONTROLLED')
    def test_video_power_independent(self):
        s=self.fly();s.set_fault('bec_12v_failure',True);self.run_sim(s,.1)
        self.assertFalse(s.video_ok());self.assertFalse(s.board.brownout);self.assertEqual(s.mode,'HOLD')
    def test_pack_disconnect(self):
        s=ElectronicSim();s.set_fault('pack_1_disconnect',True);self.run_sim(s,.1)
        self.assertEqual(s.board.bank.branch[1],0);self.assertGreater(s.voltage,10)
    def test_servo_release_delayed(self):
        s=ElectronicSim();s.command('RELEASE');self.assertTrue(s.cargo_installed)
        self.run_sim(s,2);self.assertFalse(s.cargo_installed);self.assertTrue(s.cargo_beacon);self.assertFalse(s.air_beacon)
    def test_release_idempotency_server(self):
        with tempfile.TemporaryDirectory() as d:
            s=Server(port=0,log_dir=d);addr=('127.0.0.1',49998)
            try:
                import time
                s.peers[addr]={'client':'unit','role':'controller','seq':-1,'seen':time.monotonic()}
                m=dict(v=1,kind='command',epoch=s.epoch,client='unit',id='release',seq=1,command='RELEASE',args={},expires=5)
                s.process(m,addr);s.process(m,addr)
                self.run_sim(s.sim,2)
                events=[e for e in s.sim.events if e['kind']=='cargo_release'];self.assertEqual(len(events),1)
            finally:s.close()
    def test_gear_transition(self):
        s=self.fly();s.command('GEAR',{'down':False});self.assertTrue(s.gear)
        self.run_sim(s,2);self.assertFalse(s.gear);self.assertLess(s.board.gear_position,.02)
        s.command('GEAR',{'down':True});self.assertFalse(s.gear);self.run_sim(s,2);self.assertTrue(s.gear)
    def test_battery_replacement(self):
        s=ElectronicSim();s.set_fault('soc',.4);s.command('BATTERY_REPLACE',{'temperature_c':15});self.run_sim(s,.1)
        self.assertGreater(s.soc,.99);self.assertAlmostEqual(s.battery_temp,15,delta=.1)
    def test_low_soc_land(self):
        s=self.fly();s.set_fault('soc',.19);self.run_sim(s,.2)
        self.assertEqual(s.mode,'LAND');self.assertTrue(s.land_emergency)
    def test_motor_failure_isolated(self):
        s=self.fly();s.set_fault('esc_2_failure',True);self.run_sim(s,1)
        self.assertEqual(s.mode,'UNCONTROLLED');self.assertLess(s.board.rpm[2],1)
        self.assertGreater(s.board.rpm[0],100)
    def test_bus_trace(self):
        s=ElectronicSim();self.run_sim(s,.2);self.assertGreater(s.board.bus.counts['SPI1'],30)
        self.assertTrue(any(x['device']=='gnss' for x in s.board.bus.trace) or s.board.bus.counts['UART_GNSS']>0)
    def test_watchdog_beacon(self):
        s=ElectronicSim();s.set_fault('autopilot_failure',True);self.run_sim(s,10.2,False)
        self.assertTrue(s.air_beacon)
