"""Diagnostic-only checks; no running ROS or flight controller is needed."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace as N
import unittest
import numpy as np

path=Path(__file__).resolve().parents[1]/'tools/diagnose_static_reference.py'
spec=importlib.util.spec_from_file_location('static_diagnostic',path)
diag=importlib.util.module_from_spec(spec);spec.loader.exec_module(diag)


class DiagnosticTests(unittest.TestCase):
    def test_big_endian_image_with_row_padding(self):
        msg=N(encoding='16UC1',is_bigendian=True,width=2,height=2,step=6,
              data=b'\x00\x01\x00\x02xx\x00\x03\x00\x04xx')
        np.testing.assert_array_equal(diag.image_array(msg),[[1,2],[3,4]])

    def test_short_image_rejected(self):
        with self.assertRaises(ValueError):
            diag.image_array(N(encoding='16UC1',is_bigendian=False,width=2,height=2,step=4,data=b'x'))

    def test_ray_through_vs_short_and_face_only(self):
        result=diag.ray_box(np.array([0.,0.,0.]),np.array([[3,0,0],[.5,0,0],[3,3,0]]),
                            np.array([1.,-.5,-.5]),np.array([2.,.5,.5]))
        np.testing.assert_array_equal(result,[True,False,False])
        result=diag.ray_box(np.array([0.,.5,0.]),np.array([[3,.5,0]]),
                            np.array([1.,-.5,-.5]),np.array([2.,.5,.5]))
        self.assertFalse(result[0])

    def scene(self, label=-1, distance=1.5):
        stamp=N(sec=1,nanosec=0)
        def img(values,encoding):
            return N(encoding=encoding,is_bigendian=False,width=3,height=3,step=12,
                     header=N(stamp=stamp),data=values.tobytes())
        scene=N(header=N(stamp=stamp),sequence=1,sensor_depth_max=10.,
            depth=img(np.full((3,3),distance,dtype=np.float32),'32FC1'),
            labels=img(np.full((3,3),label,dtype=np.int32),'32SC1'),
            camera_pose=N(pose=N(position=N(x=0.,y=0.,z=0.),orientation=N(x=0.,y=0.,z=0.,w=1.))))
        cfg=dict(depth_filter_margin=1,skip_pixel=2,fx=1.,fy=1.,cx=1.,cy=1.,
            depth_filter_mindist=.2,k_depth_scaling_factor=1000.,max_ray_length=4.5,
            map_size_x=10.,map_size_y=10.,map_size_z=10.,ground_height=-2.)
        return scene,cfg

    def test_unassigned_endpoint_protected(self):
        scene,cfg=self.scene()
        trace,_,_=diag.trace_voxel(scene,cfg,np.array([-.05,-.05,1.45]),.1)
        self.assertEqual(trace['label_counts'],{'-1':1})
        self.assertTrue(trace['protected_by_endpoint_or_halo'])
        self.assertEqual(trace['potential_unprotected_free_rays'],0)

    def test_invalid_label_not_a_free_ray(self):
        scene,cfg=self.scene(-2,3.)
        trace,_,_=diag.trace_voxel(scene,cfg,np.array([-.05,-.05,1.45]),.1)
        self.assertEqual(trace['geometric_crossing_rays'],0)

    def test_far_return_clears_but_no_surface_hit(self):
        scene,cfg=self.scene(-3,3.)
        trace,_,_=diag.trace_voxel(scene,cfg,np.array([-.05,-.05,1.45]),.1)
        self.assertEqual(trace['potential_unprotected_free_rays'],1)
        self.assertEqual(trace['label_counts'],{})


if __name__=='__main__':unittest.main()
