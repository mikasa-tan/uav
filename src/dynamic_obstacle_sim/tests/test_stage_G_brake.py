import unittest,time,numpy as np
from dynamic_obstacle_sim.tracking_brake import TrackingBrakeGenerator
from dynamic_obstacle_sim.tracking_reference import nominal_bounds
from dynamic_obstacle_sim.candidate_refiner import Refiner,basis
class BrakeTests(unittest.TestCase):
 def test_nominal_braking_c2_reuse(self):
  r=Refiner();g=TrackingBrakeGenerator();s=np.array([[0.,0.,1.2],[.15,0,0],[.05,0,0]])
  for k in range(2):
   c=g.generate(s,10+k*.1,r,time.perf_counter()+.1)
   np.testing.assert_allclose([basis(c)(0,i)@c.points for i in [0,1,2]],s,atol=1e-6)
   np.testing.assert_allclose([basis(c)(3,i)@c.points for i in [1,2]],0,atol=1e-6)
   self.assertTrue(np.all(np.array(nominal_bounds(c))<=.2+1e-5))
  self.assertEqual(g.setups,1);self.assertEqual(g.updates,1)
 def test_insufficient_nominal_braking_capability(self):
  r=Refiner();g=TrackingBrakeGenerator();s=np.array([[0.,0.,1.2],[.6,0,0],[0,0,0]])
  with self.assertRaises(ValueError):g.generate(s,10,r,time.perf_counter()+.1)
if __name__=='__main__':unittest.main()
