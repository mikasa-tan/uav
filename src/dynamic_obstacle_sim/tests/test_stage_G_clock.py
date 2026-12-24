import time,types,unittest
from unittest.mock import Mock,patch
import test_static_free_space as static
class ClockTests(unittest.TestCase):
 def test_expired_risk_requires_a_real_fresh_successor(self):
  from test_visual_tracking import moving_tracker
  from test_perception_v7 import normalized
  n,module,ros=static.StaticNodeTests().setup_node()
  core=moving_tracker();core.update([],13.99)
  old=normalized(core.predict(13.99));core.update([],14.)
  new=normalized(core.predict(14.))
  ros.Time.now.return_value.to_sec.return_value=14.
  n.cache.prediction=old
  self.assertEqual(n.await_risk_transition(0.),'risk_transition_timeout')
  for successor,reason in [(new,None),(dict(new,retirements={}),'risk_transition_unexplained_loss'),
    (dict(new,scene_session='other'),'risk_transition_identity_changed'),
    (dict(new,valid=False),'risk_transition_invalid')]:
   n.cache.prediction=old
   with patch.object(module.time,'sleep',side_effect=lambda _:setattr(n.cache,'prediction',successor)):
    self.assertEqual(n.await_risk_transition(time.perf_counter()+.01),reason)
 def test_deferred_odom_and_prediction_share_one_clock_sample(self):
  n,_,ros=static.StaticNodeTests().setup_node()
  n.frame='map';n.odom=None;n.estimator=Mock();n.revoke_candidates=Mock()
  now=109.374
  n.clock(now)
  v=types.SimpleNamespace(x=0.,y=0.,z=0.)
  odom=types.SimpleNamespace(header=types.SimpleNamespace(stamp=types.SimpleNamespace(to_sec=lambda:109.37116241),frame_id='map'),pose=types.SimpleNamespace(pose=types.SimpleNamespace(position=v)),twist=types.SimpleNamespace(twist=types.SimpleNamespace(linear=v)))
  n.pending_odom=(odom,time.monotonic())
  incoming=dict(static.prediction(),stamp=109.349999999,scene_sequence=2894)
  n.pending_prediction=(incoming,time.monotonic())
  spline=n.cache.spline
  # A nested callback reading the live clock here used to advance the cache
  # before the prediction was released at the outer snapshot's earlier time.
  ros.Time.now.return_value.to_sec.return_value=109.375
  n.release_odometry(now);n.release_prediction(now)
  self.assertIs(n.cache.spline,spline)
  self.assertIs(n.cache.prediction,incoming)
  self.assertIs(n.odom,odom)
  self.assertEqual(n.clock_epoch,0)
  self.assertIsNone(n.cache.trajectory_error)
  n.clock(1.)
  self.assertEqual(n.clock_epoch,1)
  self.assertIsNone(n.cache.spline);self.assertIsNone(n.cache.prediction)
  self.assertIsNone(n.grid);self.assertIsNone(n.odom)
  self.assertEqual(n.cache.trajectory_error,'clock_reset')
 def test_future_sample_never_consumed_until_clock_catches_up(self):
  n,module,ros=static.StaticNodeTests().setup_node();n.clock=Mock();n.revoke_candidates=Mock();n.odom=None
  n.frame='map';n.estimator=Mock();n.pending_odom=None
  ros.Time.now.return_value.to_sec.return_value=10.
  v=types.SimpleNamespace(x=0.,y=0.,z=0.)
  msg=types.SimpleNamespace(header=types.SimpleNamespace(stamp=types.SimpleNamespace(to_sec=lambda:10.03),frame_id='map'),pose=types.SimpleNamespace(pose=types.SimpleNamespace(position=v)),twist=types.SimpleNamespace(twist=types.SimpleNamespace(linear=v)))
  n.odom_received(msg);self.assertIsNone(n.odom);n.estimator.update.assert_not_called();n.revoke_candidates.assert_not_called()
  # A newer future message must first release the now-eligible old message;
  # it must not inherit a spent wait timer and trigger a false revocation.
  import copy
  newer=copy.deepcopy(msg);newer.header.stamp=types.SimpleNamespace(to_sec=lambda:10.06)
  n.pending_odom=(msg,time.monotonic()-.03)
  ros.Time.now.return_value.to_sec.return_value=10.04;n.odom_received(newer)
  self.assertIs(n.odom,msg);self.assertLess(time.monotonic()-n.pending_odom[1],.02)
  n.estimator.update.reset_mock()
  ros.Time.now.return_value.to_sec.return_value=10.07;n.release_odometry(10.07)
  self.assertIs(n.odom,newer);n.estimator.update.assert_called_once()
  n.revoke_candidates.assert_not_called()
 def test_future_sample_timeout_revokes(self):
  n,_,_=static.StaticNodeTests().setup_node();n.revoke_candidates=Mock()
  msg=types.SimpleNamespace(header=types.SimpleNamespace(stamp=types.SimpleNamespace(to_sec=lambda:1000.)))
  n.pending_odom=(msg,time.monotonic()-.03);n.release_odometry(10.)
  n.revoke_candidates.assert_called_once()
  self.assertEqual(n.revoke_candidates.call_args.args,('odometry_clock_wait_timeout',))
  self.assertIsNone(n.pending_odom)

class WaitEvidenceTests(unittest.TestCase):
    def setUp(self):
        self.n, module, self.ros = static.StaticNodeTests().setup_node()
        self.n.odom = None
        self.n.frame = 'map'
        self.n.estimator = Mock()
        self.n.issued = [(151, static.straight(10.), 10.1),
                         (152, static.straight(10.1), 10.2)]
        self.n.next_id = 153
        self.n.backups = Mock()
        self.n.event_pub = Mock()
        self.n.cancel_pub = Mock()
        timer = patch.object(module.time, 'monotonic', return_value=1.)
        self.mono = timer.start()
        self.addCleanup(timer.stop)

    def receive(self, stamp):
        obj = types.SimpleNamespace
        vec = obj(x=0., y=0., z=0.)
        self.n.odom_received(obj(header=obj(frame_id='map', stamp=obj(to_sec=lambda: stamp)),
                                 pose=obj(pose=obj(position=vec)), twist=obj(twist=obj(linear=vec))))

    def timeout_event(self):
        import json
        events = [json.loads(c.args[0]) for c in self.n.event_pub.publish.call_args_list]
        event, = [e for e in events if e.get('odom_wait')]
        self.assertEqual(event['reason'], 'odometry_clock_wait_timeout')
        self.assertEqual(self.n.issued, [])
        self.n.cancel_pub.publish.assert_called_once()
        self.n.backups.invalidate.assert_any_call(event['reason'])
        return event['odom_wait']

    def test_stalled_past_discard_deadline_still_cancels(self):
        self.receive(10.01)
        self.mono.return_value = 1.201
        self.n.release_odometry(10.)
        self.assertAlmostEqual(self.timeout_event()['elapsed_ms'], 201.)
        self.assertIsNone(self.n.odom)

    def test_late_eligible_sample_is_not_reused(self):
        self.receive(10.01)
        self.mono.return_value = 1.201
        self.n.release_odometry(10.02)
        self.assertIsNone(self.n.odom)
        self.assertIsNone(self.n.pending_odom)

    def test_clock_advances_during_safety_callback(self):
        self.receive(10.00031)
        self.mono.return_value = 1.021
        self.ros.Time.now.return_value.to_sec.side_effect = [10., 10.024, 10.024, 10.024]
        self.n.safety_tick(None)
        wait = self.timeout_event()
        self.assertEqual(wait['caller'], 'safety_tick')
        self.assertEqual(wait['snapshot_ros'], 10.)
        self.assertEqual(wait['live_ros'], 10.024)
        self.assertEqual(wait['target_ros'], 10.00031)
        self.assertEqual(wait['snapshot_mono'], 1.021)
        self.assertIsNone(self.n.odom)

    def test_replacement_does_not_refresh_wait(self):
        self.receive(10.01)
        self.mono.return_value = 1.009
        self.ros.Time.now.return_value.to_sec.return_value = 10.009
        self.receive(10.02)
        self.mono.return_value = 1.021
        self.n.release_odometry(10.019)
        wait = self.timeout_event()
        self.assertEqual((wait['first_target_ros'],wait['target_ros']), (10.01,10.02))
        self.assertEqual((wait['start_mono'],wait['target_mono'],wait['replacements']), (1.,1.009,1))

    def test_eligible_before_deadline_and_stale_rejection(self):
        self.receive(10.005)
        self.mono.return_value = 1.012
        self.n.release_odometry(10.006)
        self.assertEqual(self.n.odom.header.stamp.to_sec(),10.005)
        self.ros.Time.now.return_value.to_sec.return_value = 10.01
        self.receive(10.005)
        self.receive(10.002)
        self.assertEqual(self.n.odom.header.stamp.to_sec(),10.005)
        self.n.cancel_pub.publish.assert_not_called()
        self.n.truth_guard = None
        with self.assertRaisesRegex(ValueError, 'odometry_stale'):
            self.n.source_inputs(10.21)

    def test_missing_backup_rejected(self):
        from dynamic_obstacle_sim.candidate_fallback import BackupManager
        backup = BackupManager()
        self.addCleanup(backup.shutdown)
        self.assertEqual(backup.take(10., .1, None, None, None, 10., None, None),
                         (None,'backup_not_ready'))

if __name__=='__main__':unittest.main()
