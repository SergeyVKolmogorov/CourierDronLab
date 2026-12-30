import unittest
from pathlib import Path
from html.parser import HTMLParser
class PanelTests(unittest.TestCase):
 def setUp(self):self.html=(Path(__file__).resolve().parents[1]/'fpvlab/dashboard.html').read_text()
 def test_groundspeed_metric(self):self.assertIn("['Путевая скорость',i.groundspeed_mps",self.html)
 def test_removed_explanation(self):self.assertNotIn('Расчёт по скорости модели относительно ветра;',self.html)
 def test_flight_table_no_nested_metric_grid(self):self.assertIn('class="flight-table" id="flight"',self.html)
 def test_state_and_location_group(self):self.assertIn('class="drone-state-layout"',self.html);self.assertIn('class="drone-location"',self.html)
 def test_radio_two_columns(self):self.assertIn('.radio-levels{display:grid;grid-template-columns:repeat(2,minmax(0,1fr))',self.html)
 def test_unique_ids(self):
  class IDs(HTMLParser):
   def __init__(self):super().__init__();self.ids=[]
   def handle_starttag(self,tag,attrs):self.ids.extend(v for k,v in attrs if k=='id')
  parser=IDs();parser.feed(self.html);self.assertEqual(len(parser.ids),len(set(parser.ids)))
