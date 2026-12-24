"""The acceptance summary must distinguish wiring, cleanup and actual planning."""
import importlib.util
import hashlib
from pathlib import Path
import unittest
import json
import tempfile
import types
import sys
import zipfile
from unittest.mock import patch
import numpy as np

spec=importlib.util.spec_from_file_location('visual_check',Path(__file__).parents[1]/'tools/check_visual_pipeline.py')
check=importlib.util.module_from_spec(spec)
spec.loader.exec_module(check)
roi_spec=importlib.util.spec_from_file_location('replay_check',Path(__file__).parents[1]/'tools/analyze_perception_bag.py')
replay=importlib.util.module_from_spec(roi_spec);roi_spec.loader.exec_module(replay)


class AcceptanceTests(unittest.TestCase):
    def test_export_joins_map_before_image_by_scene_version(self):
        stamp=types.SimpleNamespace(to_sec=lambda:10.)
        header=types.SimpleNamespace(stamp=stamp,frame_id='map')
        scene=types.SimpleNamespace(valid=True,session='s',sequence=2,
            depth=types.SimpleNamespace(array=np.full((2,2),4.),encoding='32FC1',header=header),
            labels=types.SimpleNamespace(array=np.array([[0,1],[-1,-2]],np.int32)),
            camera_pose=types.SimpleNamespace(pose=types.SimpleNamespace(
                position=types.SimpleNamespace(x=0,y=0,z=1),orientation=types.SimpleNamespace(x=0,y=0,z=0,w=1))),
            stationary_ids=[],dynamic_ids=[1])
        grid=types.SimpleNamespace(valid=True,header=header,map_id='m',revision=1,
            shape=[2,2,2],origin=[0,0,0],resolution=.1,separation_version=4,
            static_cells=[100]+[0]*7,pending_cells=[0]*8,cells=[100]+[0]*7,
            scene_session='s',scene_sequence=2,active_risk_ids=[1],removed_object_ids=[1])
        class Bag:
            def __init__(self,*args):pass
            def __enter__(self):return self
            def __exit__(self,*args):pass
            def read_messages(self,**kwargs):
                return iter([('/ego_shadow/voxel_snapshot',grid,None),('/ego_shadow/depth_scene',scene,None)])
        bridge=types.SimpleNamespace(imgmsg_to_cv2=lambda msg,**kw:msg.array)
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);(root/'scene_0.bag').touch()
            with patch.dict(sys.modules,rosbag=types.SimpleNamespace(Bag=Bag),
                            cv_bridge=types.SimpleNamespace(CvBridge=lambda:bridge)), \
                 patch.object(sys,'argv',['export','--directory',directory]),patch('builtins.print'):
                replay.main()
            report=json.loads((root/'replay_report.json').read_text())
            self.assertEqual(report['matched_frames'],1)
            self.assertEqual(report['cleanup_verdict'],'NOT_MEASURED_NO_COMPLETE_ROI_ANNOTATIONS')
            with np.load(root/'review_frames.npz') as data:
                np.testing.assert_array_equal(data['f0_labels'],scene.labels.array)
                self.assertEqual(data['f0_static'].shape,(2,2,2))

    def test_return_package_keeps_bags_and_records_incomplete_capture(self):
        spec=importlib.util.spec_from_file_location('package_results',Path(__file__).parents[1]/'tools/package_perception_results.py')
        package=importlib.util.module_from_spec(spec);spec.loader.exec_module(package)
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);(root/'capture.log').write_text('diagnostic')
            (root/'scene_0.bag').write_bytes(b'original');(root/'scene_1.bag.active').touch()
            with patch.object(sys,'argv',['pack',directory]),patch('builtins.print'):package.main()
            with zipfile.ZipFile(root/'review_bundle.zip') as bundle:
                self.assertEqual(set(bundle.namelist()),{'capture.log','return_manifest.json'})
                manifest=json.loads(bundle.read('return_manifest.json'))
                self.assertEqual(manifest['unfinished_bags'],['scene_1.bag.active'])
            self.assertEqual((root/'scene_0.bag').read_bytes(),b'original')

    def test_roi_counts_distinguish_unknown_and_partial_crop(self):
        cells=np.zeros((4,4,4),np.int8);cells[0,0,0]=100;cells[1,0,0]=-1
        result=replay.region_counts(cells,np.zeros(3),1.,dict(min=[0,0,0],max=[2,1,1]))
        self.assertEqual(result,dict(total=2,occupied=1,unknown=1,fully_in_crop=True))
        result=replay.region_counts(cells,np.zeros(3),1.,dict(min=[-1,0,0],max=[2,1,1]))
        self.assertFalse(result['fully_in_crop'])

    def test_partial_package_includes_diagnostic_binary_and_reports_missing_roi(self):
        spec=importlib.util.spec_from_file_location('package_results',Path(__file__).parents[1]/'tools/package_perception_results.py')
        package=importlib.util.module_from_spec(spec);spec.loader.exec_module(package)
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);diag=root/'static_diag_sample';diag.mkdir()
            mask=b'\x00\x01\x00\x01';(diag/'cpp_mask.bin').write_bytes(mask)
            (root/'scene_0.bag').write_bytes(b'recording')
            with patch.object(sys,'argv',['pack',directory]),patch('builtins.print'):
                result=package.main()
            self.assertEqual(result,2)
            with zipfile.ZipFile(root/'review_bundle.zip') as bundle:
                self.assertEqual(bundle.read('static_diag_sample/cpp_mask.bin'),mask)
                self.assertNotIn('scene_0.bag',bundle.namelist())
                manifest=json.loads(bundle.read('return_manifest.json'))
                self.assertIn('regions.json',manifest['missing_review_files'])
                self.assertEqual(manifest['files'][0]['sha256'],hashlib.sha256(mask).hexdigest())
            self.assertFalse((root/'regions.json').exists())

    def test_empty_or_inverted_roi_is_not_a_success(self):
        with self.assertRaises(ValueError):
            replay.region_counts(np.zeros((3,3,3)),np.zeros(3),1.,dict(min=[1,0,0],max=[0,1,1]))
    def test_early_rejection_has_no_solver_timing_samples(self):
        result=check.summarize(dict(candidates=[dict(published=False,solver_processing_ms=0,
            timing_ms={key:0. for key in check.STAGES})]))
        self.assertEqual(result['solver_entered'],0)
        self.assertEqual(result['timing_ms']['all']['osqp_solve']['n'],0)
        self.assertIsNone(result['timing_ms']['all']['osqp_solve']['mean'])
        self.assertIsNone(result['dominant_conflict_stage'])
        result=check.summarize(dict(candidates=[dict(timing_ms=dict(submission_recheck=.01),
            timing_executed=dict(submission_recheck=False))]))
        self.assertEqual(result['timing_ms']['all']['submission_recheck']['n'],0)
    def test_timing_summary_uses_conflict_attempts_including_rejections(self):
        result=check.summarize(dict(candidates=[
            dict(published=False,baseline_status='NOMINAL_CONFLICT',reason='compute_budget_exceeded',
                 timing_ms=dict(corridor_build=100.,osqp_solve=10.)),
            dict(published=True,baseline_status='NOMINAL_CLEAR',timing_ms=dict(corridor_build=0.,osqp_solve=0.))]))
        self.assertEqual(result['dominant_conflict_stage'],'corridor_build')
        self.assertEqual(result['timing_ms']['conflict']['corridor_build']['p50'],100.)

    def test_frozen_invalid_map_and_cleanup_counter_are_not_success(self):
        data=dict(maps=[dict(stamp=4262.831,cleaned_voxels=127,joint_inputs_valid=False,
                             error='map_invalid:visual_scene_invalid')]*3,
                  visual=[dict(valid=False,status='dynamic_track_lost')]*4,
                  candidates=[dict(published=False,reason='source_session_changed_requires_new_request')])
        result=check.summarize(data)
        self.assertEqual(result['status'],'NOT_YET_VERIFIED')
        self.assertTrue(result['map_frozen'])
        self.assertEqual(result['valid_visual_frames'],0)
        self.assertEqual(result['cleaned_object_voxels'],127)

    def test_valid_chain_without_dynamic_conflict_is_not_an_avoidance_witness(self):
        data=dict(maps=[dict(stamp=10.,cleaned_voxels=2,restored_voxels=1,joint_inputs_valid=True)],
                  goals=[dict(frame='sim_world')],sources=[dict(id=1)],
                  source_reports=[dict(reason='SOURCE_READY')],
                  candidates=[dict(published=True,static_verified=True,dynamic_verified=True,
                                   obstacle_geometry='world_aabb',map_scene_session='s',
                                   dynamic_report=dict(status='NOMINAL_CLEAR'),status='UNCHANGED_CANDIDATE',
                                   baseline_status='NOMINAL_CLEAR')])
        result=check.summarize(data)
        self.assertEqual(result['published_box_candidates'],1)
        self.assertEqual(result['status'],'NOT_YET_VERIFIED')
        self.assertEqual(result['ego_source_messages'],1)
        self.assertEqual(result['restored_object_voxels'],1)
        data['candidates'][0].update(status='DYNAMIC_CANDIDATE',baseline_status='NOMINAL_CONFLICT')
        self.assertEqual(check.summarize(data)['status'],'VISUAL_SHADOW_WITNESS')


if __name__=='__main__': unittest.main()
