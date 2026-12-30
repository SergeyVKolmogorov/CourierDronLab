import unittest
from fpvlab.electronic_sim import ElectronicSim

class UIRelatedRegressions(unittest.TestCase):
    def advance(self,s,seconds):
        for k in range(round(seconds/s.c['dt'])):
            if k%10==0:s.command('HEARTBEAT')
            s.step()
    def test_vertical_velocity_does_not_drift_on_ground(self):
        s=ElectronicSim();self.advance(s,120)
        self.assertLess(abs(s.est.vel[2]),.1)
    def test_repeated_takeoff_land_commands_finish(self):
        s=ElectronicSim()
        for cycle in range(2):
            s.command('ARM');s.command('TAKEOFF',{'alt':5});self.advance(s,18)
            self.assertEqual(s.mode,'HOLD');s.command('LAND');self.advance(s,28)
            self.assertEqual(s.mode,'LANDED');self.assertFalse(s.armed)
    def test_relaunch_after_long_ground_pause(self):
        s=ElectronicSim();self.advance(s,120);s.command('ARM');s.command('TAKEOFF',{'alt':5});self.advance(s,18)
        s.command('LAND');self.advance(s,28);self.assertEqual(s.mode,'LANDED')

if __name__=='__main__':unittest.main()
