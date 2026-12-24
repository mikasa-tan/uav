"""Offline checks of the read-only alignment diagnostic; ROS is not imported."""
import importlib.util
import math
import json
import tempfile
from pathlib import Path
from unittest.mock import patch
import types
import unittest

import numpy as np

path = Path(__file__).resolve().parents[1] / 'tools' / 'frame_alignment_probe.py'
spec = importlib.util.spec_from_file_location('frame_alignment_probe', path)
probe = importlib.util.module_from_spec(spec)
spec.loader.exec_module(probe)


class FrameAlignmentTests(unittest.TestCase):
    def test_named_export_never_overwrites_or_exports_insufficient_data(self):
        report={'summary':{'sample_count':40,'candidate_yaw_only_map_from_world':
                          {'translation_m':[1.,2.,3.],'yaw_deg':-2.}}}
        with tempfile.TemporaryDirectory() as directory, patch('builtins.print'):
            path=Path(directory)/'current.json'
            config=probe.save_report(report,path)
            self.assertEqual(json.loads(path.read_text()),report)
            self.assertEqual(config,path.with_suffix('.yaml'))
            before=config.read_bytes()
            with self.assertRaisesRegex(ValueError,'exists'): probe.save_report(report,path)
            self.assertEqual(config.read_bytes(),before)
            report['summary']['sample_count']=4
            failed=Path(directory)/'failed.json'
            with self.assertRaises(ValueError): probe.save_report(report,failed)
            self.assertTrue(failed.exists())
            self.assertFalse(failed.with_suffix('.yaml').exists())
            with self.assertRaisesRegex(ValueError,'.json'): probe.save_report(report,Path(directory)/'wrong.yaml')

    def test_fresh_yaw_fit_removes_heading_mismatch_without_hiding_tilt(self):
        roll,pitch,yaw=np.radians([.18,.85,-2.09])
        rx=np.array([[1,0,0],[0,np.cos(roll),-np.sin(roll)],[0,np.sin(roll),np.cos(roll)]])
        ry=np.array([[np.cos(pitch),0,np.sin(pitch)],[0,1,0],[-np.sin(pitch),0,np.cos(pitch)]])
        rz=np.array([[np.cos(yaw),-np.sin(yaw),0],[np.sin(yaw),np.cos(yaw),0],[0,0,1]])
        r=rz@ry@rx
        # Independent matrix-to-quaternion conversion for this small rotation.
        w=np.sqrt(1+np.trace(r))/2
        q=[(r[2,1]-r[1,2])/(4*w),(r[0,2]-r[2,0])/(4*w),(r[1,0]-r[0,1])/(4*w),w]
        samples=[]
        for i in range(40):
            body={'p':[0.,0.,1.2],'q_xyzw':[0.,0.,0.,1.]}
            samples.append(dict(link_world=body,model_world=body,
                mavros_map={'p':[.02,-.01,1.13],'q_xyzw':q},
                call_start_s=10+i*.2,call_end_s=10+i*.2,mavros_stamp_s=10+i*.2))
        report={'summary':probe.summarize(samples)}
        config=probe.candidate_transform(report)
        self.assertAlmostEqual(report['summary']['candidate_yaw_only_map_from_world']['yaw_deg'],-2.09)
        self.assertEqual(config['transform']['rotation']['x'],0.)
        self.assertEqual(config['transform']['rotation']['y'],0.)
        self.assertGreater(report['summary']['relative_tilt_max_deg'],.8)
        self.assertLess(report['summary']['relative_tilt_max_deg'],.9)
        np.testing.assert_allclose(report['summary']['candidate_yaw_only_map_from_world']['translation_m'],[.02,-.01,-.07])

    def test_diagnostic_config_export_requires_enough_valid_samples(self):
        report={'summary':{'sample_count':40,'candidate_yaw_only_map_from_world':
                          {'translation_m':[1.,2.,3.],'yaw_deg':90.}}}
        out=probe.candidate_transform(report)
        self.assertEqual((out['header']['frame_id'],out['child_frame_id']),('map','world'))
        self.assertAlmostEqual(out['transform']['rotation']['z'],math.sqrt(.5))
        self.assertEqual(out['transform']['translation']['y'],2.)
        report['summary']['sample_count']=2
        with self.assertRaises(ValueError): probe.candidate_transform(report)

    def test_scoped_link_selection(self):
        self.assertEqual(probe.select_link(['iris::iris::base_link', 'other::base_link']),
                         'iris::iris::base_link')
        for names in ([], ['iris::base_link', 'iris::other::base_link']):
            with self.assertRaises(ValueError):
                probe.select_link(names)

    def test_pair_timing(self):
        self.assertIsNone(probe.pair_error(10, 10.02, 9.99, 9.9))
        for start, end, stamp in ((10, 10.3, 10), (10, 10.02, 9.8),
                                   (10, 10.02, 10.2), (10, 10.02, 9.9),
                                   (10, 9, 10), (0, 0, 0), (10, 10, float('nan'))):
            self.assertIsNotNone(probe.pair_error(start, end, stamp, 9.9))

    def test_transform_direction_and_quaternion_sign(self):
        samples = []
        for i, p in enumerate(([1, 0, 2], [-2, 1, 3], [2, -3, 0])):
            p = np.array(p)
            mapped = np.array([-p[1], p[0], p[2]]) + [3, -2, -0.06]
            sign = -1 if i % 2 else 1
            samples.append({'link_world': {'p': p, 'q_xyzw': [0, 0, 0, sign]},
                            'model_world': {'p': p, 'q_xyzw': [0, 0, 0, 1]},
                            'mavros_map': {'p': mapped, 'q_xyzw': [0, 0, sign/math.sqrt(2), sign/math.sqrt(2)]},
                            'call_start_s': 10+i, 'call_end_s': 10.01+i, 'mavros_stamp_s': 10+i})
        report = probe.summarize(samples)
        candidate = report['candidate_yaw_only_map_from_world']
        np.testing.assert_allclose(candidate['translation_m'], [3, -2, -0.06], atol=1e-12)
        self.assertAlmostEqual(candidate['yaw_deg'], 90)
        self.assertAlmostEqual(report['translation_max_deviation_m'], 0)
        np.testing.assert_allclose(report['model_to_link_translation_mean_m'], 0)

    def test_yaw_wraparound(self):
        samples = []
        for i, angle in enumerate((179, -179)):
            a = math.radians(angle)/2
            identity = {'p': [0, 0, 0], 'q_xyzw': [0, 0, 0, 1]}
            samples.append({'link_world': identity, 'model_world': identity,
                            'mavros_map': {'p': [0, 0, 0], 'q_xyzw': [0, 0, math.sin(a), math.cos(a)]},
                            'call_start_s': 1+i, 'call_end_s': 1+i, 'mavros_stamp_s': 1+i})
        report = probe.summarize(samples)
        self.assertAlmostEqual(abs(report['candidate_yaw_only_map_from_world']['yaw_deg']), 180)
        self.assertAlmostEqual(report['yaw_std_deg'], math.sqrt(2))

    def test_pose_validation(self):
        ns = types.SimpleNamespace
        p = ns(position=ns(x=0, y=0, z=0), orientation=ns(x=0, y=0, z=0, w=-1))
        self.assertEqual(probe.pose_values(p)['q_xyzw'], [0, 0, 0, -1])
        for value in (0, float('nan'), 2):
            p.orientation.w = value
            with self.assertRaises(ValueError):
                probe.pose_values(p)
        self.assertEqual(probe.summarize([])['status'], 'insufficient_samples')


if __name__ == '__main__':
    unittest.main()
