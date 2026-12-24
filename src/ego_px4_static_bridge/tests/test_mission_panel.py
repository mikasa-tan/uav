"""Offline operator-flow checks; no ROS master, GUI or aircraft is started."""
import copy
import importlib.util
from pathlib import Path
import sys
import threading
import types
import unittest
from unittest.mock import Mock, patch


NS = types.SimpleNamespace


class Stamp:
    def __init__(self, value=0):
        self.value = value

    def to_sec(self):
        return self.value


def vector(x=0, y=0, z=0):
    return NS(x=x, y=y, z=z)


def pose():
    return NS(position=vector(), orientation=NS(x=0, y=0, z=0, w=1))


def goal():
    return NS(header=NS(frame_id='map', stamp=Stamp()), pose=pose())


modules = {}
for name, symbols in {
    'rospy': {}, 'rosgraph': {},
    'geometry_msgs.msg': {'PoseStamped': goal},
    'mavros_msgs.msg': {'State': NS, 'PositionTarget': NS, 'ParamValue': NS,
                        'ExtendedState': NS(LANDED_STATE_ON_GROUND=1)},
    'mavros_msgs.srv': {'CommandBool': NS, 'SetMode': NS, 'ParamGet': NS, 'ParamSet': NS},
    'nav_msgs.msg': {'Odometry': NS}, 'rosgraph_msgs.msg': {'Log': NS},
    'sensor_msgs.msg': {'Image': NS},
    'std_srvs.srv': {'SetBool': NS, 'Trigger': NS},
}.items():
    modules[name] = types.ModuleType(name)
    modules[name].__dict__.update(symbols)
    if '.' in name:
        modules.setdefault(name.split('.')[0], types.ModuleType(name.split('.')[0]))

spec = importlib.util.spec_from_file_location(
    'mission_panel', Path(__file__).resolve().parents[1] / 'scripts' / 'mission_panel.py')
panel = importlib.util.module_from_spec(spec)
with patch.dict(sys.modules, modules):
    spec.loader.exec_module(panel)


class MissionTests(unittest.TestCase):
    def setUp(self):
        self.sim, self.wall = 50.0, 100.0
        self.calls, self.goals = [], []
        self.failures = {}
        self.px4_params = {'COM_RCL_EXCEPT': 0}
        self.refresh_depth = True
        self.move_to_goal = False
        self.ros = Mock()
        self.ros.is_shutdown.return_value = False
        self.params = {'/use_sim_time': True, '~takeoff_z': 1.2}
        self.params.update({'/ego_planner_node/grid_map/' + key: value for key, value in {
            'map_size_x': 24.0, 'map_size_y': 20.0, 'map_size_z': 4.0,
            'ground_height': -0.2, 'resolution': 0.1, 'virtual_ceil_height': 2.4}.items()})
        self.ros.get_param.side_effect = lambda name, default=None: self.params.get(name, default)
        self.ros.Time.now.side_effect = lambda: Stamp(self.sim)
        self.ros.ROSException = type('ROSException', (Exception,), {})
        self.ros.ServiceException = type('ServiceException', (Exception,), {})
        self.ros.ServiceProxy.side_effect = lambda name, kind: lambda **kw: self.service(name, kw)
        self.pub = self.ros.Publisher.return_value
        self.pub.get_num_connections.return_value = 1
        self.pub.publish.side_effect = self.publish
        self.pubs = [('/mavros/setpoint_raw/local', ['/ego_offboard_bridge']),
                     ('/planning/bspline', ['/ego_planner_node']),
                     ('/planning/pos_cmd', ['/traj_server'])]
        graph = Mock()
        graph.Master.return_value.getSystemState.side_effect = lambda: [self.pubs, [], []]
        for p in (patch.object(panel, 'rospy', self.ros), patch.object(panel, 'rosgraph', graph),
                  patch.object(panel, 'time', NS(monotonic=lambda: self.wall, sleep=self.advance))):
            p.start()
            self.addCleanup(p.stop)
        self.m = panel.Mission()
        self.m.update('state', NS(connected=True, armed=False, mode='POSCTL'))
        self.m.update('extended', NS(landed_state=1))
        self.odom = NS(header=NS(stamp=Stamp(self.sim), frame_id='map'),
                       pose=NS(pose=pose()), twist=NS(twist=NS(linear=vector())))
        self.m.update('odom', self.odom)
        self.m.update('depth', NS(header=NS(stamp=Stamp(self.sim))))
        self.m.update('stream', NS(header=NS(stamp=Stamp(self.sim))))

    def advance(self, seconds):
        self.sim += seconds
        self.wall += seconds
        for key in ('state', 'extended', 'odom', 'depth', 'stream'):
            if key == 'depth' and not self.refresh_depth:
                continue
            msg = copy.deepcopy(self.m.data[key])
            if hasattr(msg, 'header'):
                msg.header.stamp = Stamp(self.sim)
            self.m.update(key, msg)

    def service(self, name, kwargs):
        self.calls.append((name, kwargs))
        if name in self.failures:
            return NS(success=False, mode_sent=False, message='test rejection')
        if name == '/mavros/param/get':
            return NS(success=True, value=NS(integer=self.px4_params[kwargs['param_id']]))
        if name == '/mavros/param/set':
            self.px4_params[kwargs['param_id']] = kwargs['value'].integer
            return NS(success=True, value=NS(integer=kwargs['value'].integer))
        if name == '/mavros/set_mode':
            self.m.data['state'].mode = kwargs['custom_mode']
        if name == '/mavros/cmd/arming':
            self.m.data['state'].armed = kwargs['value']
            self.m.data['odom'].pose.pose.position.z = self.m.z
        return NS(success=True, mode_sent=True)

    def publish(self, msg):
        self.calls.append(('goal', {}))
        self.goals.append(copy.deepcopy(msg))
        if self.move_to_goal:
            self.m.data['odom'].pose.pose.position = copy.deepcopy(msg.pose.position)

    def hovering(self):
        self.m.data['state'].armed = True
        self.m.data['state'].mode = 'OFFBOARD'
        self.m.data['odom'].pose.pose.position = vector(1, 2, 1.2)

    def test_startup_does_not_arm_or_send_goal(self):
        self.assertEqual(self.calls, [])
        self.assertIsNone(self.m.home)

    def test_takeoff_order_and_home_capture(self):
        self.m.takeoff(0)
        self.assertEqual([name for name, _ in self.calls], [
            '/mavros/param/get', '/mavros/param/set', '/mavros/param/get',
            '/ego_offboard_bridge/takeoff', '/mavros/set_mode', '/mavros/cmd/arming'])
        self.assertEqual(self.calls[4][1]['custom_mode'], 'OFFBOARD')
        self.assertEqual(self.px4_params['COM_RCL_EXCEPT'], 4)
        self.assertGreaterEqual(self.sim, 53)
        self.assertEqual(self.m.home.pose.position.z, 1.2)
        self.assertIsNone(self.m.last_goal)

    def test_rejected_mode_never_arms(self):
        self.failures['/mavros/set_mode'] = True
        with self.assertRaisesRegex(RuntimeError, 'test rejection'):
            self.m.takeoff(0)
        self.assertNotIn('/mavros/cmd/arming', [name for name, _ in self.calls])

    def test_mode_ack_without_state_change_never_arms(self):
        def ack_only(name, kwargs):
            if name == '/mavros/set_mode':
                self.calls.append((name, kwargs))
                return NS(success=True, mode_sent=True)
            return self.service(name, kwargs)
        self.ros.ServiceProxy.side_effect = lambda name, kind: lambda **kw: ack_only(name, kw)
        with self.assertRaisesRegex(RuntimeError, '超时'):
            self.m.takeoff(0)
        self.assertNotIn('/mavros/cmd/arming', [name for name, _ in self.calls])

    def test_rc_loss_exception_preserves_other_bits_and_is_idempotent(self):
        self.px4_params['COM_RCL_EXCEPT'] = 3
        self.assertEqual(self.m.prepare_offboard_rc_loss(0), 7)
        self.calls.clear()
        self.assertEqual(self.m.prepare_offboard_rc_loss(0), 7)
        self.assertTrue(all(name == '/mavros/param/get' for name, _ in self.calls))

    def test_rc_loss_param_failure_prevents_mode_change_and_arming(self):
        for service in ('/mavros/param/get', '/mavros/param/set'):
            with self.subTest(service=service):
                self.calls.clear()
                self.failures = {service: True}
                with self.assertRaisesRegex(RuntimeError, 'test rejection'):
                    self.m.takeoff(0)
                self.assertFalse(any(name in ('/mavros/set_mode', '/mavros/cmd/arming',
                                             '/ego_offboard_bridge/takeoff')
                                     for name, _ in self.calls))

    def test_rc_loss_param_readback_mismatch_prevents_takeoff(self):
        def ignore_write(name, kwargs):
            if name == '/mavros/param/set':
                return NS(success=True, value=NS(integer=kwargs['value'].integer))
            return self.service(name, kwargs)
        self.ros.ServiceProxy.side_effect = lambda name, kind: lambda **kw: ignore_write(name, kw)
        with self.assertRaisesRegex(RuntimeError, '回读不一致'):
            self.m.takeoff(0)
        self.assertNotIn('/mavros/cmd/arming', [name for name, _ in self.calls])

    def test_rc_loss_write_ack_mismatch_prevents_takeoff(self):
        def wrong_ack(name, kwargs):
            if name == '/mavros/param/set':
                return NS(success=True, value=NS(integer=0))
            return self.service(name, kwargs)
        self.ros.ServiceProxy.side_effect = lambda name, kind: lambda **kw: wrong_ack(name, kw)
        with self.assertRaisesRegex(RuntimeError, '写入值不匹配'):
            self.m.takeoff(0)
        self.assertNotIn('/mavros/cmd/arming', [name for name, _ in self.calls])

    def test_arming_during_parameter_read_prevents_write(self):
        original = self.service
        def armed_after_read(name, kwargs):
            reply = original(name, kwargs)
            if name == '/mavros/param/get':
                self.m.data['state'].armed = True
            return reply
        self.ros.ServiceProxy.side_effect = lambda name, kind: lambda **kw: armed_after_read(name, kw)
        with self.assertRaisesRegex(RuntimeError, '未解锁'):
            self.m.prepare_offboard_rc_loss(0)
        self.assertEqual([name for name, _ in self.calls], ['/mavros/param/get'])

    def test_invalid_rc_loss_mask_is_not_overwritten(self):
        self.px4_params['COM_RCL_EXCEPT'] = -1
        with self.assertRaisesRegex(RuntimeError, '无效位掩码'):
            self.m.prepare_offboard_rc_loss(0)
        self.assertEqual([name for name, _ in self.calls], ['/mavros/param/get'])

    def test_rc_loss_config_requires_grounded_disarmed_simulator(self):
        for condition in ('hardware', 'armed', 'airborne', 'stale', 'disconnected'):
            with self.subTest(condition=condition):
                self.params['/use_sim_time'] = condition != 'hardware'
                self.m.data['state'].armed = condition == 'armed'
                self.m.data['state'].connected = condition != 'disconnected'
                self.m.data['extended'].landed_state = 2 if condition == 'airborne' else 1
                self.m.received['state'] = self.wall - 4 if condition == 'stale' else self.wall
                with self.assertRaises(RuntimeError):
                    self.m.prepare_offboard_rc_loss(0)
                self.assertEqual(self.calls, [])

    def test_cancelled_rc_loss_configuration_never_arms(self):
        original = self.service
        def cancel_after_write(name, kwargs):
            reply = original(name, kwargs)
            if name == '/mavros/param/set':
                self.m.generation += 1
            return reply
        self.ros.ServiceProxy.side_effect = lambda name, kind: lambda **kw: cancel_after_write(name, kw)
        with self.assertRaises(panel.Cancelled):
            self.m.takeoff(0)
        self.assertNotIn('/mavros/cmd/arming', [name for name, _ in self.calls])

    def test_takeoff_from_rtl_selects_offboard_before_arming(self):
        self.m.data['state'].mode = 'AUTO.RTL'
        self.m.takeoff(0)
        self.assertEqual(self.m.data['state'].mode, 'OFFBOARD')
        names = [name for name, _ in self.calls]
        self.assertLess(names.index('/mavros/set_mode'), names.index('/mavros/cmd/arming'))

    def test_armed_or_airborne_takeoff_is_rejected(self):
        for armed, landed in ((True, 1), (False, 2)):
            with self.subTest(armed=armed, landed=landed):
                self.m.data['state'].armed = armed
                self.m.data['extended'].landed_state = landed
                with self.assertRaises(RuntimeError):
                    self.m.takeoff(0)
                self.assertEqual(self.calls, [])

    def test_stale_depth_prevents_follow_and_goal(self):
        self.hovering()
        self.m.data['depth'].header.stamp = Stamp(self.sim - 1)
        with self.assertRaisesRegex(RuntimeError, '深度'):
            self.m.send_goal(0, goal())
        self.assertEqual(self.calls, [])

    def test_paused_clock_does_not_keep_inputs_fresh(self):
        self.wall += 4
        self.assertTrue(self.m.problem())
        self.assertFalse(self.m.flying())

    def test_other_controller_blocks_takeoff(self):
        self.pubs.append(('/mavros/setpoint_position/local', ['/old_controller']))
        with self.assertRaisesRegex(RuntimeError, '控制源'):
            self.m.takeoff(0)
        self.assertEqual(self.calls, [])

    def test_goal_is_enabled_then_stamped_and_sent(self):
        self.hovering()
        target = goal()
        target.pose.position = vector(5, -3, 0)
        self.m.send_goal(0, target, remember=True)
        self.assertEqual([name for name, _ in self.calls], ['/ego_offboard_bridge/follow', 'goal'])
        sent = self.goals[0]
        self.assertEqual((sent.pose.position.x, sent.pose.position.y, sent.pose.position.z), (5, -3, 1.2))
        self.assertEqual(sent.header.stamp.to_sec(), self.sim)
        self.assertEqual(target.pose.position.z, 0)
        self.assertEqual(self.m.last_goal.pose.position.x, 5)

    def test_bad_goal_or_moving_aircraft_is_rejected(self):
        self.hovering()
        for frame, x, speed in (('world', 1, 0), ('map', float('nan'), 0), ('map', 1, 0.3)):
            with self.subTest(frame=frame, x=x, speed=speed):
                target = goal()
                target.header.frame_id = frame
                target.pose.position.x = x
                self.m.data['odom'].twist.twist.linear.x = speed
                with self.assertRaises(RuntimeError):
                    self.m.send_goal(0, target)
                self.assertEqual(self.calls, [])

    def test_failed_follow_does_not_publish_goal(self):
        self.hovering()
        self.failures['/ego_offboard_bridge/follow'] = True
        with self.assertRaises(RuntimeError):
            self.m.send_goal(0, goal())
        self.assertEqual(self.goals, [])

    def test_return_does_not_replace_saved_endpoint(self):
        self.hovering()
        self.m.execute(0, 'save', None)
        endpoint = goal()
        endpoint.pose.position.x = 5
        self.m.execute(0, 'goal', endpoint)
        self.m.execute(0, 'home', None)
        self.m.execute(0, 'repeat', None)
        self.assertEqual([g.pose.position.x for g in self.goals], [5, 1, 5])

    def test_cancelled_takeoff_cannot_arm(self):
        original = self.service
        def cancel_after_mode(name, kwargs):
            reply = original(name, kwargs)
            if name == '/mavros/set_mode':
                self.m.generation += 1
                self.m.action = 'hold'
            return reply
        self.ros.ServiceProxy.side_effect = lambda name, kind: lambda **kw: cancel_after_mode(name, kw)
        with self.assertRaises(panel.Cancelled):
            self.m.takeoff(0)
        self.assertNotIn('/mavros/cmd/arming', [name for name, _ in self.calls])

    def test_landing_survives_missing_bridge_and_time_reset(self):
        self.hovering()
        self.m.invalid_clock = True
        self.m.action = 'land'
        self.failures['/ego_offboard_bridge/hold'] = True
        self.m.execute(0, 'land', None)
        self.assertEqual(self.calls[-1], ('/mavros/set_mode', {'base_mode': 0, 'custom_mode': 'AUTO.LAND'}))
        self.m.action = 'goal'
        with self.assertRaises(panel.Cancelled):
            self.m.check(0)

    def test_failed_gui_goal_requests_hold(self):
        self.hovering()
        self.failures['/ego_offboard_bridge/follow'] = True
        with patch.object(panel.threading, 'Thread') as thread:
            thread.return_value.start.side_effect = lambda: thread.call_args.kwargs['target']()
            self.m.submit('goal', goal())
        self.assertEqual([name for name, _ in self.calls], [
            '/ego_offboard_bridge/follow', '/ego_offboard_bridge/hold'])
        self.assertFalse(self.m.busy)
        self.assertIn('操作失败', self.m.status)
        self.assertEqual(self.goals, [])

    def test_urgent_button_can_interrupt_busy_or_invalid_clock(self):
        self.hovering()
        self.m.busy = True
        with patch.object(panel.threading, 'Thread') as thread:
            thread.return_value.start.side_effect = lambda: thread.call_args.kwargs['target']()
            self.m.submit('goal', goal())
            self.assertEqual(self.calls, [])
            self.m.submit('hold')
            self.assertEqual(self.calls[-1][0], '/ego_offboard_bridge/hold')
            self.m.invalid_clock = True
            token = self.m.generation
            self.m.submit('takeoff')
            self.assertEqual(token, self.m.generation)
            self.m.submit('land')
            self.assertEqual(self.calls[-1][1]['custom_mode'], 'AUTO.LAND')

    def test_coordinate_route_uses_input_start_then_end_at_fixed_height(self):
        self.hovering()
        self.move_to_goal = True
        self.m.coordinate_route(0, (('2.5', '-1.0'), ('5.0', '-3.0')))
        self.assertEqual([(g.pose.position.x, g.pose.position.y, g.pose.position.z)
                          for g in self.goals], [(2.5, -1.0, 1.2), (5.0, -3.0, 1.2)])
        self.assertEqual(self.m.home.pose.position.x, 2.5)
        self.assertEqual(self.m.last_goal.pose.position.x, 5.0)
        self.assertGreaterEqual(self.sim, 52.0)
        self.assertEqual(self.calls[-1][0], '/ego_offboard_bridge/hold')
        self.assertIn('已到达输入终点', self.m.status)

    def test_invalid_endpoint_never_moves_to_start(self):
        self.hovering()
        for endpoint in (('', '2'), ('abc', '2'), ('NaN', '2'), ('1', 'inf'), ('12', '0'), ('0', '-10')):
            with self.subTest(endpoint=endpoint):
                with self.assertRaises(RuntimeError):
                    self.m.coordinate_route(0, (('3', '4'), endpoint))
                self.assertEqual(self.calls, [])

    def test_missing_map_rejected_and_legacy_ceiling_ignored(self):
        self.params['/ego_planner_node/grid_map/map_size_x'] = None
        with self.assertRaisesRegex(RuntimeError, '地图范围'):
            self.m.coordinate_goal(('0', '0'))
        self.params['/ego_planner_node/grid_map/map_size_x'] = 24
        self.params['/ego_planner_node/grid_map/virtual_ceil_height'] = 1.2
        self.hovering()
        self.m.coordinate_goal(('0', '0'))

    def test_coordinate_route_does_not_arm_from_ground(self):
        with self.assertRaisesRegex(RuntimeError, '先起飞'):
            self.m.coordinate_route(0, (('0', '0'), ('3', '2')))
        self.assertEqual(self.calls, [])

    def test_old_control_bridge_without_status_service_blocks_route(self):
        self.hovering()
        self.ros.wait_for_service.side_effect = self.ros.ROSException('status service missing')
        with self.assertRaises(self.ros.ROSException):
            self.m.coordinate_route(0, (('2', '2'), ('5', '3')))
        self.assertEqual(self.calls, [])

    def test_already_at_start_skips_zero_distance_plan(self):
        self.hovering()
        self.move_to_goal = True
        self.m.coordinate_route(0, (('1', '2'), ('3', '4')))
        self.assertEqual(len(self.goals), 1)
        self.assertEqual(self.goals[0].pose.position.x, 3)

    def test_identical_current_start_and_end_only_holds(self):
        self.hovering()
        self.m.coordinate_route(0, (('1', '2'), ('1', '2')))
        self.assertEqual(self.goals, [])
        self.assertTrue(all(name == '/ego_offboard_bridge/hold' for name, _ in self.calls))

    def test_start_timeout_never_sends_endpoint(self):
        self.hovering()
        with self.assertRaisesRegex(RuntimeError, '超时'):
            self.m.coordinate_route(0, (('2', '2'), ('5', '3')))
        self.assertEqual(len(self.goals), 1)
        self.assertEqual(self.goals[0].pose.position.x, 2)

    def test_bridge_hold_aborts_route_before_endpoint(self):
        self.hovering()
        self.move_to_goal = True
        self.failures['/ego_offboard_bridge/following_status'] = True
        with patch.object(panel.threading, 'Thread') as thread:
            thread.return_value.start.side_effect = lambda: thread.call_args.kwargs['target']()
            self.m.submit('route', (('2', '2'), ('5', '3')))
        self.assertEqual(len(self.goals), 1)
        self.assertEqual(self.calls[-1][0], '/ego_offboard_bridge/hold')
        self.assertIn('操作失败', self.m.status)

    def test_cancel_between_points_never_sends_endpoint(self):
        self.hovering()
        self.move_to_goal = True
        original = self.service
        def cancel_on_status(name, kwargs):
            reply = original(name, kwargs)
            if name == '/ego_offboard_bridge/following_status':
                self.m.generation += 1
                self.m.action = 'hold'
            return reply
        self.ros.ServiceProxy.side_effect = lambda name, kind: lambda **kw: cancel_on_status(name, kw)
        with self.assertRaises(panel.Cancelled):
            self.m.coordinate_route(0, (('2', '2'), ('5', '3')))
        self.assertEqual(len(self.goals), 1)

    def test_arrival_requires_low_speed_and_actual_position(self):
        self.hovering()
        target = self.m.coordinate_goal(('1', '2'))
        self.assertTrue(self.m.reached(target))
        self.m.data['odom'].twist.twist.linear.x = 0.3
        self.assertFalse(self.m.reached(target))
        self.m.data['odom'].twist.twist.linear.x = 0
        self.m.data['odom'].pose.pose.position.x += 0.21
        self.assertFalse(self.m.reached(target))

    def test_depth_loss_during_first_leg_stops_sequence(self):
        self.hovering()
        self.move_to_goal = True
        self.refresh_depth = False
        with self.assertRaisesRegex(RuntimeError, '深度'):
            self.m.coordinate_route(0, (('2', '2'), ('5', '3')))
        self.assertEqual(len(self.goals), 1)

    def test_mode_change_during_first_leg_stops_sequence(self):
        self.hovering()
        def publish_then_exit_offboard(msg):
            self.publish(msg)
            self.m.data['state'].mode = 'POSCTL'
        self.pub.publish.side_effect = publish_then_exit_offboard
        with self.assertRaisesRegex(RuntimeError, 'OFFBOARD'):
            self.m.coordinate_route(0, (('2', '2'), ('5', '3')))
        self.assertEqual(len(self.goals), 1)


class OffboardStatusTests(unittest.TestCase):
    def test_status_reports_guard_stop_without_reenabling_follow(self):
        stubs = dict(modules)
        for name, symbols in {
            'tf': {}, 'tf.transformations': {'euler_from_quaternion': Mock()},
            'quadrotor_msgs': {}, 'quadrotor_msgs.msg': {'PositionCommand': NS},
            'ego_planner': {}, 'ego_planner.msg': {'Bspline': NS, 'CandidateExecutionPermit': NS},
            'std_msgs.msg': {'Int64': NS, 'String': NS},
            'std_srvs.srv': {'Trigger': NS, 'SetBool': NS,
                            'TriggerResponse': lambda success, message: NS(success=success, message=message),
                            'SetBoolResponse': NS},
        }.items():
            stubs[name] = types.ModuleType(name)
            stubs[name].__dict__.update(symbols)
        source = Path(__file__).resolve().parents[1] / 'scripts' / 'offboard_bridge.py'
        spec = importlib.util.spec_from_file_location('offboard_bridge', source)
        module = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, stubs):
            spec.loader.exec_module(module)
        bridge = module.Offboard.__new__(module.Offboard)
        bridge.lock, bridge.odom = threading.RLock(), None
        bridge.follow, bridge.tracking = True, True
        self.assertTrue(bridge.following_status(None).success)
        self.assertTrue(bridge.tracking)
        with patch.object(module, 'rospy', Mock()):
            bridge.stop_following('tracking error exceeded bound')
        self.assertFalse(bridge.following_status(None).success)
        self.assertFalse(bridge.follow)


if __name__ == '__main__':
    unittest.main()
