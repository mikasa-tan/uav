import unittest,time,copy,numpy as np
from dynamic_obstacle_sim.candidate_refiner import Refiner,basis
from dynamic_obstacle_sim.candidate_fallback import BackupManager
from dynamic_obstacle_sim.tracking_brake import TrackingBrakeGenerator
from dynamic_obstacle_sim.tracking_reference import standard_profile
from test_candidate_refiner import prediction
from test_stage_A_reference import free_grid
class GovernedTests(unittest.TestCase):
 def test_complete_rolling_goal_and_stop_with_full_checks(self):
  r=Refiner(require_static=True);r.tracking_mode='governed'
  state=np.array([[0.,0.,1.2],[0.,0.,0.],[0.,0.,0.]])
  source=standard_profile(state,[2.,0.,1.2],10.)
  previous=None;arrived=False
  for k in range(230):
   now=10+k*.1
   if previous is not None:state=np.array([basis(previous)(.1,i)@previous.points for i in [0,1,2]])
   r.tracking_measured=state.copy()
   p=prediction(center=[20.,20.,1.2],velocity=[0,0,0],stamp=now)
   result=r.refine(source,p,now,True,free_grid(now),state,np.array([2,0,1.2]),previous,now+.1)
   self.assertIsNotNone(result['candidate'],(k,result['reason']))
   previous=result['candidate'];self.assertTrue(result['static_verified']);self.assertTrue(result['dynamic_verified'])
   if np.linalg.norm(state[0]-[2,0,1.2])<.05 and np.linalg.norm(state[1])<.03:arrived=True
  self.assertTrue(arrived)
 def test_blocked_reference_is_not_accepted(self):
  r=Refiner(require_static=True);r.tracking_mode='governed';s=np.array([[0.,0.,1.2],[0.,0.,0.],[0.,0.,0.]])
  source=standard_profile(s,[2,0,1.2],10.);g=free_grid(10.);g.center_free=np.zeros_like(g.center_free)
  out=r.refine(source,prediction(stamp=10),10,True,g,s,np.array([2,0,1.2]),None,10.1)
  self.assertIsNone(out['candidate'])
 def test_backup_actual_state_and_full_map_recheck(self):
  r=Refiner(require_static=True);r.tracking_mode='governed';g=BackupManager(generator=TrackingBrakeGenerator())
  state=np.array([[0.,0.,1.2],[.1,0.,0.],[0.,0.,0.]])
  p=prediction(center=[20,20,1.2],velocity=[0,0,0],stamp=10);grid=free_grid(10);epoch=(1,0,0)
  try:
   g.prepare_now(state,10.1,.1,p,grid,10,r,epoch)
   result,why=g.take(10.1,.1,state,p,grid,10,r,epoch,measured_state=state)
   self.assertIsNotNone(result,why);self.assertEqual(result['backup_binding']['source'],'nominal_jerk_brake_full_horizon')
   bad=state.copy();bad[0,0]+=.051
   self.assertIsNone(g.take(10.1,.1,state,p,grid,10,r,epoch,measured_state=bad)[0])
   blocked=free_grid(10);blocked.revision=2;blocked.center_free=np.zeros_like(blocked.center_free)
   self.assertIsNone(g.take(10.1,.1,state,p,blocked,10,r,epoch,measured_state=state)[0])
  finally:g.shutdown()
if __name__=='__main__':unittest.main()
