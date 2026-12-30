import unittest, math, json, tempfile
from pathlib import Path
from fpvlab.model import Sim
from fpvlab.electronic_sim import ElectronicSim
from fpvlab.routes import catalogue,spiral_route
from fpvlab.server import Server,dumps

class FleetRouteTests(unittest.TestCase):
    def sim(self):return Sim({'home_lat':54.991520,'home_lon':73.371512,'radius_m':50000,'default_route_enabled':True})
    def test_catalogue_scope(self):
        c=catalogue();self.assertEqual(len(c['offices']),88);self.assertEqual(c['total_search_results'],99)
        self.assertEqual(len({(q['lat'],q['lon']) for q in c['offices']}),88)
    def test_nearest_first(self):
        s=self.sim();ds=[math.hypot(q['x'],q['y']) for q in s.route];self.assertEqual(ds[0],min(ds));self.assertIn('99',s.route[0]['name'])
    def test_expanding_rings(self):
        p=self.sim().route[1:];rings=[int(math.hypot(q['x'],q['y'])//2000) for q in p];self.assertEqual(rings,sorted(rings))
    def test_all_catalogue_points_once(self):
        p=self.sim().route;self.assertEqual(len(p),88);self.assertEqual(len({(q['lat'],q['lon']) for q in p}),88)
    def test_default_route_flyby(self):self.assertTrue(all(not q['delivery'] for q in self.sim().route))
    def test_no_route_without_opt_in(self):self.assertEqual(Sim().route,[])
    def test_default_start_queues_auto(self):
        s=self.sim();s.command('ARM');s.command('START');self.assertEqual(s.mode,'TAKEOFF');self.assertEqual(s.after_takeoff,'AUTO')
    def test_operator_route_preserved(self):
        s=self.sim();s.command('MISSION',{'points':[{'x':10,'y':0,'z':5}]});self.assertEqual(s.route_source,'operator');self.assertEqual(len(s.route),1)
    def test_restore_default(self):
        s=self.sim();s.command('MISSION',{'points':[{'x':10,'y':0,'z':5}]});s.command('DEFAULT_ROUTE');self.assertEqual(len(s.route),88)
    def test_restore_forbidden_armed(self):
        s=self.sim();s.command('ARM')
        with self.assertRaises(ValueError):s.command('DEFAULT_ROUTE')
    def test_low_energy_requests_battery(self):
        s=self.sim();s.command('ARM');s.command('START');s.pos=[100,0,10];s.mode='AUTO';s.soc=.29;s.safety();self.assertTrue(s.battery_service_required);self.assertEqual(s.mode,'RTL')
    def test_critical_battery_overrides_return(self):
        s=self.sim();s.armed=True;s.pos=[100,0,10];s.mode='AUTO';s.soc=.19;s.safety();self.assertEqual(s.mode,'LAND');self.assertTrue(s.land_emergency)
    def test_battery_replace_in_air_rejected(self):
        s=self.sim();s.armed=True;s.pos[2]=10
        with self.assertRaises(ValueError):s.command('BATTERY_REPLACE')
    def test_replace_preserves_unvisited_index(self):
        s=self.sim();s.index=3;s.battery_service_required=True;s.land_emergency=True;s.command('BATTERY_REPLACE');self.assertEqual(s.index,3);self.assertFalse(s.battery_service_required);self.assertFalse(s.land_emergency);self.assertFalse(s.armed)
    def test_safe_relaunch_after_replacement(self):
        s=self.sim();s.index=3;s.battery_service_required=True;s.command('BATTERY_REPLACE');s.command('ARM');s.command('START');self.assertEqual(s.index,3);self.assertEqual(s.after_takeoff,'AUTO')
    def test_256_route_points_supported(self):
        s=self.sim();s.command('MISSION',{'points':[{'x':i,'y':0,'z':5} for i in range(256)]});self.assertEqual(len(s.route),256)
    def test_independent_drone_states(self):
        a,b=self.sim(),self.sim();a.soc=.2;a.index=5;self.assertEqual(b.soc,1);self.assertEqual(b.index,0)
    def test_radio_model_explicit(self):
        bands=self.sim().telemetry()['radio_bands'];self.assertEqual(len(bands),4);self.assertTrue(all(q['model'] for q in bands));self.assertTrue(all('МГц' in q['band'] for q in bands))
    def test_default_electronic_backend(self):
        s=ElectronicSim({'home_lat':54.991520,'home_lon':73.371512,'radius_m':50000,'default_route_enabled':True});d=s.telemetry();dumps(d);self.assertEqual(d['route_info']['count'],88)
    def test_geofence_not_silently_truncated(self):
        with self.assertRaises(ValueError):Sim({'home_lat':54.991520,'home_lon':73.371512,'radius_m':7000,'default_route_enabled':True})
    def test_emergency_replacement_allows_fresh_start(self):
        s=self.sim();s.soc=.19;s.pos[2]=10;s.armed=True;s.mode='AUTO';s.safety()
        self.assertTrue(s.land_emergency)
        s.pos[2]=0;s.armed=False;s.mode='LANDED';s.command('BATTERY_REPLACE',{'temperature_c':20})
        self.assertFalse(s.land_emergency);self.assertFalse(s.battery_service_required)
        s.command('ARM');s.command('START');self.assertEqual(s.mode,'TAKEOFF')
    def test_battery_notice_repeats_after_another_replacement(self):
        s=self.sim();s.request_battery_service();s.command('BATTERY_REPLACE',{'temperature_c':20});s.request_battery_service()
        self.assertEqual(sum(e['kind']=='battery_service_required' for e in s.events),2)
    def test_model_signal_decreases_with_distance(self):
        s=self.sim();near=s.telemetry()['radio_bands'][0]['rssi_dbm'];s.pos[0]=4000
        self.assertLess(s.telemetry()['radio_bands'][0]['rssi_dbm'],near)
    def test_model_radio_uplink_blackout(self):
        s=self.sim();s.faults['uplink_blackout']=True
        self.assertFalse(s.telemetry()['radio_bands'][0]['available'])
if __name__=='__main__':unittest.main()
