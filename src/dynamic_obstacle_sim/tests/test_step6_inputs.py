import importlib.util
from pathlib import Path
import unittest
spec=importlib.util.spec_from_file_location('check',Path(__file__).resolve().parents[1]/'tools/check_step6_inputs.py')
check=importlib.util.module_from_spec(spec);spec.loader.exec_module(check)

class InputTests(unittest.TestCase):
    def data(self):
        d={k:dict(stamp=10.,frame='world' if k=='raw' else 'map',valid=True,reason='') for k in ('raw','map','prediction','grid','odom')}
        d['odom'].update(height=1.2,speed=.01)
        d['state']=dict(stamp=10.,valid=True)
        return d
    def test_missing_tf_and_no_input_are_not_pass(self):
        d=self.data();d.pop('map');d['prediction'].update(valid=False,reason='no_input')
        self.assertEqual(check.issues(d,10.1,False,True),['missing_map_world_tf','missing_map','invalid_prediction:no_input'])
    def test_stale_clock_and_ground_flight_are_rejected(self):
        d=self.data();d['odom']['height']=0.;d['state']['valid']=False
        r=check.issues(d,10.5,True,False,True)
        self.assertIn('stale_prediction',r);self.assertIn('clock_not_advancing',r)
        self.assertIn('vehicle_not_stably_airborne',r);self.assertIn('vehicle_not_armed_offboard',r)
    def test_current_valid_inputs(self):
        self.assertEqual(check.issues(self.data(),10.1,True,True,True),[])
