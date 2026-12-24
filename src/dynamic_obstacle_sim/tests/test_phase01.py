import unittest,time,threading
import types,importlib.util
from pathlib import Path
from unittest.mock import patch
from dynamic_obstacle_sim.stage_timing import TimedRLock,PhaseTrace
from dynamic_obstacle_sim.execution_slot import execution_slot
from dynamic_obstacle_sim.shadow_source import source_clock_state
import test_static_free_space as static

class Phase01Tests(unittest.TestCase):
 def test_real_qp_records_seed_setup_solve_and_residual(self):
  from test_candidate_refiner import refine
  result=refine();names={r['phase'] for r in result['phase_trace']}
  self.assertTrue({'seed_total','matrix_stack_reduce_csc','solve','original_unit_residual'}<=names)
  self.assertGreater(len(result['solver_calls']),0)
  self.assertGreater(result['solver_calls'][0]['A_nnz'],0)
 def test_recorded_regression_and_backpressure(self):
  with self.assertRaisesRegex(ValueError,'backpressure'):execution_slot(94.136,.1,94.244)
  self.assertAlmostEqual(execution_slot(94.15,.1,94.244),94.344)
  with self.assertRaisesRegex(ValueError,'backpressure'):execution_slot(94.1,.1,95.)
  self.assertEqual(execution_slot(1.,.1,None),1.1)
 def test_revoke_preserves_committed_slot_clock_reset_clears(self):
  n,_,_=static.StaticNodeTests().setup_node();n.committed_start=94.244
  n.revoke_candidates('test');self.assertEqual(n.committed_start,94.244)
  n.cache.last_now=95.;n.clock(1.);self.assertIsNone(n.committed_start)
 def test_future_source_wait_not_retimed(self):
  self.assertEqual(source_clock_state(161.04,161.021),'wait')
  self.assertEqual(source_clock_state(161.04,161.04),'ready')
  self.assertEqual(source_clock_state(161.1,161.021),'source_from_future')
 def test_trace_retains_failed_phase(self):
  t=PhaseTrace()
  with self.assertRaises(ValueError):
   with t.phase('matrix','left'):raise ValueError('budget')
  self.assertEqual(t.failed,'matrix');self.assertEqual(t.rows[0]['seed'],'left')
  self.assertGreaterEqual(t.rows[0]['thread_cpu_ms'],0)
 def test_lock_wait_and_nested_hold(self):
  lock=TimedRLock();entered=threading.Event();release=threading.Event()
  def owner():
   with lock:entered.set();release.wait(1)
  worker=threading.Thread(target=owner);worker.start();entered.wait(1)
  timer=threading.Timer(.025,release.set);timer.start()
  with lock:
   with lock:pass
  worker.join();timer.join();wait,hold=lock.totals()
  self.assertGreater(wait,.005);self.assertGreaterEqual(hold,0)
 def test_future_odometry_is_held_then_applied_without_stamp_change(self):
  n,_,ros=static.StaticNodeTests().setup_node();n.odom=None
  vec=types.SimpleNamespace(x=0.,y=0.,z=0.)
  msg=types.SimpleNamespace(header=types.SimpleNamespace(frame_id='map',stamp=types.SimpleNamespace(to_sec=lambda:10.012)),pose=types.SimpleNamespace(pose=types.SimpleNamespace(position=vec)),twist=types.SimpleNamespace(twist=types.SimpleNamespace(linear=vec)))
  n.odom_received(msg);self.assertIsNone(n.odom);self.assertIsNotNone(n.pending_odom)
  ros.Time.now.return_value.to_sec.return_value=10.015
  n.release_odometry(10.015);self.assertIs(n.odom,msg);self.assertEqual(n.estimator.stamp,10.012)
  old=types.SimpleNamespace(header=types.SimpleNamespace(frame_id='map',stamp=types.SimpleNamespace(to_sec=lambda:10.001)))
  n.odom_received(old);self.assertIs(n.odom,msg)
 def test_analyzer_does_not_pass_empty_data(self):
  path=Path(__file__).resolve().parents[1]/'tools/analyze_phase01.py'
  spec=importlib.util.spec_from_file_location('phase01_analysis',path);mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
  self.assertEqual(mod.analyze([])['status'],'INCOMPLETE_TELEMETRY')
