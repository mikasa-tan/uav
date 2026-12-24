import time,unittest
from unittest.mock import Mock
import test_static_free_space as static
class TransactionTests(unittest.TestCase):
 def node(self):
  n,_,_=static.StaticNodeTests().setup_node();n.grid=object();n.grid_token=2;n.prediction_token=3;n.revision=0
  return n
 def test_changed_prediction_is_recertified_before_commit(self):
  n=self.node();result=dict(candidate=object(),submission_deadline=time.perf_counter()+.1)
  n.recheck_updated_inputs=Mock(side_effect=[(n.grid,2,{},2,'publication_inputs_changed'),(n.grid,2,{},3,None)])
  with n.submission_transaction(result,n.grid,2,{},2,0) as checked:self.assertIsNone(checked[-1]);self.assertEqual(checked[3],3)
  self.assertEqual(n.recheck_updated_inputs.call_count,2)
 def test_continuously_changing_inputs_are_bounded(self):
  n=self.node();result=dict(candidate=object(),submission_deadline=time.perf_counter()+.1)
  n.recheck_updated_inputs=Mock(return_value=(n.grid,2,{},2,'publication_inputs_changed'))
  with n.submission_transaction(result,n.grid,2,{},2,0) as checked:self.assertEqual(checked[-1],'publication_inputs_changed')
  self.assertEqual(n.recheck_updated_inputs.call_count,3)
 def test_collision_and_state_failures_are_not_retried(self):
  for failure in ['latest_prediction_recheck_failed:collision','latest_moving_state_inconsistent']:
   n=self.node();result=dict(candidate=object(),submission_deadline=time.perf_counter()+.1)
   n.recheck_updated_inputs=Mock(return_value=(n.grid,2,{},2,failure))
   with n.submission_transaction(result,n.grid,2,{},2,0) as checked:self.assertEqual(checked[-1],failure)
   self.assertEqual(n.recheck_updated_inputs.call_count,1)
if __name__=='__main__':unittest.main()
