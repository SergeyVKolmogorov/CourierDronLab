import unittest
from fpvlab.electronic_sim import ElectronicSim
class ServiceLineTests(unittest.TestCase):
    def test_idle_status_not_service_command(self):
        s=ElectronicSim();s.command('STATUS');s.command('HEARTBEAT')
        self.assertFalse(s.last_service_command)
    def test_poll_does_not_replace_operator_command(self):
        s=ElectronicSim();s.command('ARM');last=dict(s.last_service_command)
        s.command('STATUS');s.command('HEARTBEAT')
        self.assertEqual(last,s.last_service_command)
