"""Ray geometry and missing-data gates, independent of ROS and SciPy."""
import unittest
import warnings
import numpy as np
from dynamic_obstacle_sim.geometry_check import (three_face_rotation, frame_residuals,
    evaluate_geometry, OPTICAL_TO_GAZEBO)


def render(origin, directions, center, rotation):
    # Independently intersect all six bounded face planes; keep the nearest visible hit.
    o=(origin-center)@rotation; d=directions@rotation
    nearest=np.full(len(d),np.inf)
    for axis in range(3):
        for sign in (-1,1):
            with np.errstate(divide='ignore',invalid='ignore'):
                t=(sign*.3-o[axis])/d[:,axis]
                hit=o+t[:,None]*d
            valid=(t>.3)&np.all(abs(hit)<=.30000001,axis=1)
            nearest[valid]=np.minimum(nearest[valid],t[valid])
    nearest[~np.isfinite(nearest)]=np.nan
    return nearest


class GeometryCheckTests(unittest.TestCase):
    def rays(self):
        yy,xx=np.mgrid[0:480:2,0:640:2]
        return np.stack(((xx.ravel()-320)/319.9348,(yy.ravel()-240)/319.9348,np.ones(xx.size)),axis=1)@OPTICAL_TO_GAZEBO.T

    def test_target_rotation_is_right_handed_and_all_faces_are_well_exposed(self):
        for camera in ([0.,0.,0.],[1.,2.,3.],[-2.,-3.,4.],[0.,0.,2.]):
            center=np.array([2.,.7,-.55]); camera=np.array(camera)
            r=three_face_rotation(center,camera)
            np.testing.assert_allclose(r.T@r,np.eye(3),atol=1e-12)
            self.assertAlmostEqual(np.linalg.det(r),1.)
            view=(camera-center)/np.linalg.norm(camera-center)
            np.testing.assert_allclose(view@r,np.full(3,1/np.sqrt(3)),atol=1e-12)

    def test_tilted_cube_passes_exact_depth_but_large_offset_still_fails(self):
        origin=np.array([.12,.0325,.02]); center=np.array([2.,.7,-.55]); rays=self.rays()
        r=three_face_rotation(center,origin); depth=render(origin,rays,center,r)
        for shift,expect in [(np.zeros(3),True),(np.array([0.,0.,.025]),True),(np.array([.2,0.,0.]),False)]:
            errors,_=frame_residuals(depth,origin+shift,rays,center,r,np.full(3,.3))
            report=evaluate_geometry(errors,[.02]*20,[.2]*20,20)
            self.assertEqual(report['passed'],expect,report)
            self.assertTrue(all(f['pixels']>=100 for f in report['faces'].values()))

    def test_grazing_depth_amplifies_small_normal_offset(self):
        origin=np.array([.12,.0325,.02]); center=np.array([2.,.7,-.55]); rays=self.rays()
        depth=render(origin,rays,center,np.eye(3))
        errors,normal=frame_residuals(depth,origin+[0.,0.,.025],rays,center,np.eye(3),np.full(3,.3))
        finite=np.isfinite(errors[2])
        self.assertGreater(np.median(errors[2][finite]),.08)
        self.assertAlmostEqual(float(np.median(abs(normal[2][finite]))),.025)
        self.assertLessEqual(float(np.max(abs(normal[2][finite]))),.025+1e-12)

    def test_nan_depth_stays_failed_without_runtime_warning(self):
        with warnings.catch_warnings():
            warnings.simplefilter('error',RuntimeWarning)
            report=evaluate_geometry([[.01]*100,[.01]*100,[.01]*94+[float('nan')]*6],[.01]*20,[.2]*20,20)
        self.assertFalse(report['passed'])
        self.assertEqual(report['faces']['2']['within_8cm_fraction'],.94)
        report=evaluate_geometry([[.01]*100]*3,[.01]*19+[float('nan')],[.2]*20,20)
        self.assertFalse(report['passed'])


if __name__=='__main__': unittest.main()
