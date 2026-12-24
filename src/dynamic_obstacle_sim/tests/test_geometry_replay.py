import importlib.util
from pathlib import Path
import unittest
import numpy as np
import test_geometry_check as geometry_tests
from dynamic_obstacle_sim.geometry_check import OPTICAL_TO_GAZEBO, three_face_rotation

path=Path(__file__).resolve().parents[1]/'tools/analyze_step6_geometry.py'
spec=importlib.util.spec_from_file_location('geometry_replay',path)
replay=importlib.util.module_from_spec(spec);spec.loader.exec_module(replay)


class ReplayTests(unittest.TestCase):
    def samples(self,shift=None,angle=0.):
        origin=np.array([.12,.0325,.02]);center=np.array([2.,.7,-.55])
        rotation=three_face_rotation(center,origin)
        directions=geometry_tests.GeometryCheckTests().rays()
        c,s=np.cos(angle),np.sin(angle)
        error=np.array([[c,-s,0],[s,c,0],[0,0,1]])
        values=dict(depth=geometry_tests.render(origin,directions,center,rotation),reference_p=origin,
            reference_r=OPTICAL_TO_GAZEBO, optical_world=origin+(np.zeros(3) if shift is None else shift),
            camera_to_world=error@OPTICAL_TO_GAZEBO,cube_center=center,cube_r=rotation,stamp=10.)
        return dict(rays=directions@OPTICAL_TO_GAZEBO,
                    **{'frame_0_'+key:value for key,value in values.items()})

    def test_orientation_and_position_replacements_are_distinguished(self):
        for shift,angle,expected in [(None,.05,'orientation'),([.2,0,0],0.,'position')]:
            data=self.samples(shift,angle);result=replay.analyze(data)
            self.assertTrue(result['sampled_cases']['gazebo_reference']['sampled_depth_gate'])
            self.assertEqual(result['diagnostic_hint'],expected+'_replacement_removes_sampled_failure')
            self.assertAlmostEqual(result['frames'][0]['camera_world_rotation_error_rpy_deg'][2],np.degrees(angle))
            self.assertFalse(result['execution_authorized'])
            self.assertTrue(result['diagnostic_only'])
        data=self.samples()
        roll,pitch=.02,-.01
        rx=np.array([[1,0,0],[0,np.cos(roll),-np.sin(roll)],[0,np.sin(roll),np.cos(roll)]])
        ry=np.array([[np.cos(pitch),0,np.sin(pitch)],[0,1,0],[-np.sin(pitch),0,np.cos(pitch)]])
        data['frame_0_camera_to_world']=ry@rx@OPTICAL_TO_GAZEBO
        result=replay.analyze(data)
        np.testing.assert_allclose(result['frames'][0]['camera_world_rotation_error_rpy_deg'],
                                   np.degrees([roll,pitch,0]),atol=1e-10)

    def test_exact_pose_and_missing_depth_never_override_live_gate(self):
        data=self.samples();result=replay.analyze(data)
        self.assertEqual(result['sampled_frames'],1)
        self.assertEqual(result['diagnostic_hint'],'saved_subset_passes_cannot_override_full_live_report')
        data['frame_0_depth'][:]=np.nan
        self.assertEqual(replay.analyze(data)['diagnostic_hint'],'saved_reference_also_fails_check_data_and_visibility')

    def test_bad_rotations_and_wrong_ray_convention_rejected(self):
        data=self.samples();data['frame_0_reference_r']=np.zeros((3,3))
        with self.assertRaisesRegex(ValueError,'rotation'): replay.analyze(data)
        data=self.samples();data['rays']*=2
        with self.assertRaisesRegex(ValueError,'axial'): replay.analyze(data)


if __name__=='__main__':unittest.main()
