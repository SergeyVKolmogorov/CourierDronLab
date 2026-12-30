import unittest,math
from fpvlab.model import Sim
from fpvlab.electronic_sim import ElectronicSim

class MissionInstrumentsTests(unittest.TestCase):
    def setup_air(self,cls=Sim):
        s=cls();s.command('ARM');s.pos=[0.,0.,5.];s.mode='HOLD';s.target=list(s.pos)
        if hasattr(s,'est'):s.est.pos=list(s.pos)
        s.command('MISSION',{'points':[{'x':35,'y':0,'z':5}]})
        return s
    def test_start_hover_both_backends(self):
        for cls in (Sim,ElectronicSim):
            s=self.setup_air(cls);s.command('START');self.assertEqual(s.mode,'AUTO')
    def test_start_does_not_need_deployed_gear_airborne(self):
        for cls in (Sim,ElectronicSim):
            s=self.setup_air(cls);s.command('GEAR',{'down':False});s.command('START');self.assertEqual(s.mode,'AUTO')
    def test_start_does_not_need_lidar_in_air(self):
        s=self.setup_air();s.set_fault('lidar_failure',True);s.command('START');self.assertEqual(s.mode,'AUTO')
    def test_inflight_status_has_no_ground_preflight(self):
        for cls in (Sim,ElectronicSim):
            s=self.setup_air(cls);self.assertNotIn('preflight',s.command('STATUS'));self.assertIsNone(s.control_state()['ground_checks'])
    def test_ground_start_still_checks_gear(self):
        s=Sim();s.command('ARM');s.gear=False;s.command('MISSION',{'points':[{'x':20,'y':0,'z':5}]})
        with self.assertRaises(ValueError):s.command('START')
    def test_ground_start_launches_route(self):
        for cls in (Sim,ElectronicSim):
            s=cls();s.command('MISSION',{'points':[{'x':20,'y':0,'z':5}]});s.command('ARM');s.command('START',{'alt':5});self.assertEqual(s.mode,'TAKEOFF');self.assertEqual(s.after_takeoff,'AUTO')
    def test_hover_resume_preserves_index(self):
        s=self.setup_air();s.route.append(s.point({'x':60,'y':0,'z':5}));s.index=1;s.command('START');s.command('HOLD');s.command('START');self.assertEqual(s.index,1);self.assertEqual(s.mode,'AUTO')
    def test_climb_can_queue_route(self):
        for cls in (Sim,ElectronicSim):
            s=cls();s.command('ARM');s.command('TAKEOFF',{'alt':5});s.command('MISSION',{'points':[{'x':20,'y':0,'z':5}]});s.command('START');self.assertEqual(s.mode,'TAKEOFF');self.assertEqual(s.after_takeoff,'AUTO')
    def test_no_disarm_during_takeoff(self):
        s=Sim();s.command('ARM');s.command('TAKEOFF')
        with self.assertRaises(ValueError):s.command('DISARM')
    def test_no_repeated_takeoff_during_takeoff(self):
        s=Sim();s.command('ARM');s.command('TAKEOFF')
        with self.assertRaises(ValueError):s.command('TAKEOFF')
    def test_start_empty_route_rejected(self):
        s=Sim();s.command('ARM')
        with self.assertRaises(ValueError):s.command('START')
    def test_mission_not_allowed_during_landing(self):
        s=self.setup_air();s.command('LAND')
        with self.assertRaises(ValueError):s.command('START')
    def test_mission_requires_gnss(self):
        s=self.setup_air();s.set_fault('gnss_loss',True)
        with self.assertRaises(ValueError):s.command('START')
    def test_gear_retract_forbidden_during_landing(self):
        s=self.setup_air();s.command('LAND')
        with self.assertRaises(ValueError):s.command('GEAR',{'down':False})
    def test_ground_gear_retract_rejected(self):
        for cls in (Sim,ElectronicSim):
            with self.assertRaises(ValueError):cls().command('GEAR',{'down':False})
    def test_relative_air_velocity_with_wind(self):
        s=Sim({'wind_e_mps':3,'wind_n_mps':4});s.vel=[3,4,0];self.assertAlmostEqual(s.flight_instruments()['airspeed_mps'],0);self.assertAlmostEqual(s.flight_instruments()['groundspeed_mps'],5)
    def test_attitude_and_vsi_units(self):
        s=Sim();s.att=[math.pi/6,-math.pi/12,0];s.vel[2]=-1.2;i=s.flight_instruments();self.assertAlmostEqual(i['roll_deg'],30);self.assertAlmostEqual(i['pitch_deg'],-15);self.assertAlmostEqual(i['vertical_speed_mps'],-1.2)
    def test_telemetry_control_has_state(self):
        for cls in (Sim,ElectronicSim):
            s=cls();d=s.telemetry();self.assertIn('instruments',d);self.assertFalse(d['control']['available']['START']);self.assertEqual(d['control']['disabled_reasons']['START'],'empty route')
    def test_replace_mission_pauses_flight(self):
        s=self.setup_air();s.command('START');s.command('MISSION',{'points':[{'x':50,'y':10,'z':5}]});self.assertEqual(s.mode,'HOLD')
