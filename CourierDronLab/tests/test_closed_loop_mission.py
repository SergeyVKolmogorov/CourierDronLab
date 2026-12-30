import unittest
from fpvlab.electronic_sim import ElectronicSim

class ClosedLoopMissionRegression(unittest.TestCase):
    def advance(self,s,seconds):
        for k in range(round(seconds/s.c['dt'])):
            if k%10==0:s.command('HEARTBEAT')
            s.step()
    def test_airborne_start_above_lidar_range_and_with_gear_up(self):
        s=ElectronicSim();s.command('ARM');s.command('TAKEOFF',{'alt':15})
        self.advance(s,22);self.assertEqual(s.mode,'HOLD')
        s.command('GEAR',{'down':False});self.advance(s,2)
        self.assertTrue(s.last_sensors['switches']['gear_up']);self.assertFalse(s.last_sensors['lidar']['ok'])
        s.command('MISSION',{'points':[{'x':70,'y':0,'z':15}]})
        s.set_fault('soc',.85);self.assertTrue(s.control_state()['available']['START'])
        s.command('START');self.advance(s,3)
        self.assertEqual(s.mode,'AUTO');self.assertGreater(s.pos[0],2)
        self.assertIsNone(s.control_state()['ground_checks'])
