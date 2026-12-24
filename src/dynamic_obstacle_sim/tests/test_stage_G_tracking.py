import unittest
import numpy as np
from scipy.interpolate import BSpline
from dynamic_obstacle_sim.tracking_reference import standard_profile,nominal_bounds,TrackingGovernor,governed_reference

class TrackingTests(unittest.TestCase):
    def test_stationary_start_has_no_roundoff_internal_stop(self):
        from dynamic_obstacle_sim.tracking_reference import from_jerks
        from dynamic_obstacle_sim.candidate_refiner import moves_without_internal_stop
        for position in ([0.,0.,0.],[.015781992789185677,.011016533787003511,1.1935836683318735]):
            state=np.array([position,[0,0,0],[0,0,0]],float)
            curve=from_jerks(state,np.tile([-.046841091,.17,.001926677],(30,1)),10.1)
            self.assertTrue(moves_without_internal_stop(curve))
    def test_profile_and_c2_all_slots(self):
        for speed in (.2,.3,.4,.5):
            state=np.array([[0,0,1.2],[.001,-.001,0],[.001,0,0.]])
            p=standard_profile(state,[2,0,1.2],1.,speed,speed,speed)
            b=BSpline(p.u,p.points,3)
            np.testing.assert_allclose([b(0,i) for i in (0,1,2)],state,atol=1e-10)
            self.assertTrue(np.all(np.array(nominal_bounds(p))<=speed+1e-6))
            np.testing.assert_allclose([b(p.motion_end-p.start,i) for i in (0,1,2)],[[2,0,1.2],[0,0,0],[0,0,0]],atol=1e-8)
            for k in range(int((p.motion_end-p.start)/.1)):
                chunk=BSpline(np.arange(-3,34)*.1,p.points[k:k+33],3)
                np.testing.assert_allclose([chunk(0,i) for i in (0,1,2)],[b(k*.1,i) for i in (0,1,2)],atol=1e-9)
    def test_reject_moving_start(self):
        with self.assertRaisesRegex(ValueError,'stationary'):
            standard_profile([[0,0,1],[.3,0,0],[0,0,0]],[2,0,1],0)
    def test_run06_early_warning(self):
        governor=TrackingGovernor();zero=np.zeros((3,3));events=[]
        for k,e in enumerate([.00194,.00247,.00459,.01541,.02530,.03626,.04739,.05960]):
            measured=zero.copy();measured[0,0]=-e
            events.append(governor.update(98.3+k*.1,zero,measured))
        self.assertTrue(events[4]['recovery_requested'])
        self.assertGreater(.05,events[4]['state_error'][0])
        self.assertGreater(events[-1]['state_error'][0],.05)
    def test_velocity_warning(self):
        m=np.zeros((3,3));m[1,0]=.08
        self.assertTrue(TrackingGovernor().update(1,np.zeros((3,3)),m)['recovery_requested'])
    def test_governed_c2_and_reachable_endpoint(self):
        s=np.array([[0.,0.,1.2],[0.,0.,0.],[0.,0.,0.]])
        source=standard_profile(s,[2,0,1.2],1)
        ref,info=governed_reference(source,1,s,3,np.array([2,0,1.2]),.2,.2,.2)
        b=BSpline(ref.u,ref.points,3)
        np.testing.assert_allclose([b(0,i) for i in (0,1,2)],s,atol=1e-10)
        self.assertLess(ref.evaluate(ref.end)[0],.6)
        self.assertTrue(np.all(np.array(nominal_bounds(ref))<=.2+1e-6))
if __name__=='__main__':unittest.main()
