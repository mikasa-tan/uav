"""Offline interface checks. No ROS master, Gazebo or aircraft is started."""
import copy
import importlib.util
import math
from pathlib import Path
import sys
import threading
import types
import unittest
from unittest.mock import Mock, patch

import numpy as np

NS = types.SimpleNamespace


class Stamp:
    def __init__(self, value=0):
        self.value = float(value)

    def to_sec(self):
        return self.value

    def __add__(self, other):
        return Stamp(self.value + other.value)

    def __sub__(self, other):
        return Stamp(self.value - other.value)

    def __lt__(self, other):
        return self.value < other.value

    def __le__(self, other):
        return self.value <= other.value

    def __eq__(self, other):
        return isinstance(other, Stamp) and self.value == other.value


def vector(x=0, y=0, z=0):
    return NS(x=x, y=y, z=z)


def pose():
    return NS(position=vector(), orientation=NS(x=0, y=0, z=0, w=1))


def obstacle():
    return NS(id=0, pose=pose(), twist=NS(linear=vector(), angular=vector()),
              accel=NS(linear=vector(), angular=vector()), size=vector())


def array():
    return NS(header=NS(stamp=Stamp(), frame_id='world'), obstacles=[])


def matrix(q):
    # Independent Rodrigues form to stand in for the ROS tf library offline.
    v, w = np.asarray(q[:3]), q[3]
    cross = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    result = np.eye(4)
    result[:3, :3] += 2 * w * cross + 2 * cross @ cross
    return result


def multiply(a, b):
    a, b = np.asarray(a), np.asarray(b)
    return np.r_[a[3] * b[:3] + b[3] * a[:3] + np.cross(a[:3], b[:3]),
                 a[3] * b[3] - np.dot(a[:3], b[:3])]


ros = Mock()
ros.Duration.from_sec.side_effect = Stamp
modules = {'rospy': ros, 'rospkg': Mock()}
for name, symbols in {
    'gazebo_msgs.msg': {'ModelState': lambda: NS(pose=pose(), twist=NS(linear=vector()))},
    'gazebo_msgs.srv': {'SpawnModel': NS},
    'geometry_msgs.msg': {'Pose': pose},
    'std_srvs.srv': {'Trigger': NS, 'TriggerResponse': NS},
    'dynamic_obstacle_sim.msg': {'DynamicObstacle': obstacle, 'DynamicObstacleArray': array},
    'tf2_ros': {key: type(key, (Exception,), {}) for key in
                ('LookupException', 'ConnectivityException', 'ExtrapolationException')},
    'tf.transformations': {'quaternion_matrix': matrix, 'quaternion_multiply': multiply},
}.items():
    modules[name] = types.ModuleType(name)
    modules[name].__dict__.update(symbols)
    if '.' in name:
        modules.setdefault(name.split('.')[0], types.ModuleType(name.split('.')[0]))


def load(name):
    path = Path(__file__).resolve().parents[1] / 'scripts' / (name + '.py')
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, modules):
        spec.loader.exec_module(module)
    return module


generator = load('dynamic_obstacle_generator')
bridge = load('obstacle_frame_bridge')


def config(**changes):
    result = dict(id=0, model_name='box', motion='crossing', start=[0, -2.4, 0.8],
                  velocity=[0, 0.4, 0], size=[0.6, 0.6, 1.6])
    result.update(changes)
    return result


class DynamicInputTests(unittest.TestCase):
    def setUp(self):
        ros.reset_mock()
        ros.Time.now.return_value = Stamp(100)
        ros.get_param.side_effect = lambda key, default=None: default
        self.node = generator.DynamicObstacleGenerator.__new__(generator.DynamicObstacleGenerator)
        self.node.__dict__.update(
            frame_id='world', gazebo_reference_frame='world', start_time=Stamp(103),
            start_delay=3.0, duration=12.0, publish_rate=20.0, loop=False,
            base_episode=0, seed=42, last_sample_index=-1, last_episode=None,
            last_update_time=Stamp(100), clock_invalid=False, lock=threading.RLock(),
            position_noise_std=(0, 0, 0), velocity_noise_std=(0, 0, 0),
            obstacles=[generator.MotionSpec(config())],
            ground_truth_pub=Mock(), observation_pub=Mock(), model_state_pub=Mock())

    def tick(self, time):
        self.node._update(NS(current_real=Stamp(time)))
        return self.node.ground_truth_pub.publish.call_args.args[0]

    def sample(self):
        msg = self.node._make_array(0, 1, 1.0, Stamp(100), noisy=False)
        item = msg.obstacles[0]
        item.pose.position = vector(1, 2, 3)
        item.pose.orientation = NS(x=0, y=0, z=0, w=1)
        item.twist.linear = vector(1, 0, 0)
        item.twist.angular = vector(0, 1, 0)
        item.accel.linear = vector(1, 2, 0)
        item.position_covariance = [1, 0, 0, 0, 4, 0, 0, 0, 9]
        return msg

    def adapter(self):
        node = bridge.ObstacleFrameBridge.__new__(bridge.ObstacleFrameBridge)
        node.__dict__.update(source='world', target='map', max_age=0.2,
                             lock=threading.RLock(), fixed_transform=None, invalid=False,
                             last_stamp=Stamp(0), last_now=Stamp(100), publisher=Mock(), buffer=Mock())
        node.buffer.lookup_transform.return_value = NS(transform=NS(
            translation=vector(10, -3, 0.5), rotation=NS(x=0, y=0, z=0, w=1)))
        return node

    def test_radius_covers_3d_box(self):
        self.assertAlmostEqual(self.node.obstacles[0].radius, math.sqrt(3.28) / 2)
        for changes in ({'radius': 0.43}, {'radius': float('nan')}, {'size': [1, 0, 1]},
                        {'start': [float('nan'), 0, 0]}, {'turn_time': float('inf')}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                generator.MotionSpec(config(**changes))

    def test_startup_publishes_stationary_state(self):
        msg = self.tick(100.1)
        self.assertLess(msg.episode_time, 0)
        self.assertAlmostEqual(msg.obstacles[0].pose.position.y, -2.4)
        self.assertEqual(msg.obstacles[0].twist.linear.y, 0)
        self.assertEqual(self.node.model_state_pub.publish.call_args.args[0].twist.linear.y, 0)

    def test_motion_then_continuous_end_hold(self):
        middle = self.tick(109)
        self.assertAlmostEqual(middle.obstacles[0].pose.position.y, 0)
        self.assertAlmostEqual(middle.obstacles[0].twist.linear.y, 0.4)
        end = self.tick(115)
        later = self.tick(120)
        self.assertGreater(later.header.stamp.to_sec(), end.header.stamp.to_sec())
        self.assertGreater(later.sample_index, end.sample_index)
        self.assertGreater(later.episode_time, 12)
        self.assertAlmostEqual(later.obstacles[0].pose.position.y, 2.4)
        self.assertEqual(later.obstacles[0].twist.linear.y, 0)
        self.assertEqual(self.node.model_state_pub.publish.call_args.args[0].twist.linear.y, 0)

    def test_skip_backlog_and_duplicate_bucket(self):
        self.tick(101)
        self.tick(101.01)
        self.assertEqual(self.node.ground_truth_pub.publish.call_count, 1)
        latest = self.tick(114)
        self.assertEqual(self.node.ground_truth_pub.publish.call_count, 2)
        self.assertAlmostEqual(latest.header.stamp.to_sec(), 114)

    def test_loop_boundary_and_monotone_sample_ids(self):
        self.node.loop = True
        before = self.tick(114.95)
        endpoint = self.tick(115)
        after = self.tick(115.05)
        self.assertAlmostEqual(endpoint.obstacles[0].pose.position.y, 2.4)
        self.assertEqual(after.episode, 1)
        self.assertGreater(after.sample_index, before.sample_index)
        self.assertAlmostEqual(after.obstacles[0].pose.position.y, 2.38)
        self.assertAlmostEqual(after.obstacles[0].twist.linear.y, -0.4)
        start = self.tick(127)
        next_leg = self.tick(127.05)
        self.assertAlmostEqual(start.obstacles[0].pose.position.y, -2.4)
        self.assertEqual(next_leg.episode, 2)
        self.assertGreater(next_leg.sample_index, after.sample_index)
        self.assertAlmostEqual(next_leg.obstacles[0].pose.position.y, -2.38)
        self.assertAlmostEqual(next_leg.obstacles[0].twist.linear.y, 0.4)

    def test_loop_retraces_all_motion_modes(self):
        self.node.loop = True
        self.node.base_episode = 7
        self.node.obstacles = [generator.MotionSpec(config(
            id=index, motion=motion, acceleration=[0.1, 0.2, 0],
            turn_time=4, velocity_after=[-0.5, 0, 0]))
            for index, motion in enumerate(sorted(generator.MotionSpec.SUPPORTED))]
        for elapsed, motion_time, direction in (
                (-1, 0, 0), (3, 3, 1), (6, 6, 1), (12, 12, -1),
                (15, 9, -1), (21, 3, -1), (24, 0, 1), (27, 3, 1),
                (51, 3, 1), (60, 12, -1)):
            msg = self.tick(103 + elapsed)
            observed = self.node.observation_pub.publish.call_args.args[0]
            commands = self.node.model_state_pub.publish.call_args_list[-len(self.node.obstacles):]
            for spec, item, observation, command in zip(
                    self.node.obstacles, msg.obstacles, observed.obstacles, commands):
                with self.subTest(motion=spec.motion, elapsed=elapsed):
                    position, velocity, acceleration = spec.state(motion_time)
                    velocity = np.array(velocity) * direction
                    acceleration = acceleration if direction else (0, 0, 0)
                    np.testing.assert_allclose(bridge.vector(item.pose.position), position)
                    np.testing.assert_allclose(bridge.vector(item.twist.linear), velocity)
                    np.testing.assert_allclose(bridge.vector(item.accel.linear), acceleration)
                    self.assertEqual(item.motion_type, spec.motion)
                    self.assertEqual(command.args[0].pose, item.pose)
                    self.assertEqual(command.args[0].twist.linear, item.twist.linear)
                    self.assertEqual(observation.pose, item.pose)
                    self.assertEqual(observation.twist.linear, item.twist.linear)
                    self.assertEqual(observation.motion_type, 'unknown')
                    self.assertEqual(observation.accel.linear, vector())
        ros.Time.now.return_value = Stamp(200)
        self.assertTrue(self.node._restart(None).success)
        restarted = self.tick(203)
        self.assertEqual(restarted.episode, 7)
        self.assertEqual(restarted.obstacles[0].pose.position, vector(0, -2.4, 0.8))
        self.assertEqual(restarted.obstacles[0].twist.linear, vector(0, 0.4, 0))

    def test_non_loop_end_hold_for_all_motion_modes(self):
        self.node.obstacles = [generator.MotionSpec(config(
            id=index, motion=motion, acceleration=[0.1, 0.2, 0],
            turn_time=4, velocity_after=[-0.5, 0, 0]))
            for index, motion in enumerate(sorted(generator.MotionSpec.SUPPORTED))]
        for time in (115, 116, 150):
            msg = self.tick(time)
            commands = self.node.model_state_pub.publish.call_args_list[-len(self.node.obstacles):]
            for spec, item, command in zip(self.node.obstacles, msg.obstacles, commands):
                with self.subTest(motion=spec.motion, time=time):
                    position, _, _ = spec.state(self.node.duration)
                    np.testing.assert_allclose(bridge.vector(item.pose.position), position)
                    self.assertEqual(item.twist.linear, vector())
                    self.assertEqual(item.accel.linear, vector())
                    self.assertEqual(command.args[0].pose, item.pose)
                    self.assertEqual(command.args[0].twist.linear, vector())

    def test_restart_and_repeatability(self):
        self.node.position_noise_std = (0.05, 0.05, 0.02)
        self.tick(109)
        first = copy.deepcopy(self.node.observation_pub.publish.call_args.args[0])
        ros.Time.now.return_value = Stamp(200)
        self.assertTrue(self.node._restart(None).success)
        self.tick(209)
        second = self.node.observation_pub.publish.call_args.args[0]
        self.assertEqual(first.sample_index, second.sample_index)
        self.assertEqual(first.obstacles[0].pose, second.obstacles[0].pose)
        self.assertEqual(second.obstacles[0].motion_type, 'unknown')

    def test_clock_reset_stops_output(self):
        self.tick(109)
        self.tick(105)
        self.tick(110)
        self.assertTrue(self.node.clock_invalid)
        self.assertEqual(self.node.ground_truth_pub.publish.call_count, 1)
        self.assertFalse(self.node._restart(None).success)

    def test_zero_simulation_time_not_published(self):
        self.node.last_update_time = Stamp(0)
        self.node.start_time = Stamp(3)
        self.node._update(NS(current_real=Stamp(0)))
        self.node.ground_truth_pub.publish.assert_not_called()

    def test_noisy_observation_hides_motion_and_acceleration(self):
        self.node.obstacles = [generator.MotionSpec(config(
            motion='constant_acceleration', acceleration=[0.2, 0, 0]))]
        self.node.position_noise_std = (0.05, 0.05, 0.02)
        msg = self.node._make_array(0, 5, 2, Stamp(105), noisy=True)
        item = msg.obstacles[0]
        self.assertEqual(item.motion_type, 'unknown')
        self.assertEqual(item.accel.linear, vector())
        self.assertAlmostEqual(item.position_covariance[0], 0.0025)

    def test_rotate_all_fields_without_mutating_input(self):
        source = self.sample()
        saved = copy.deepcopy(source)
        q = np.array([0, 0, math.sqrt(0.5), math.sqrt(0.5)])
        output = bridge.transform_obstacles(source, np.array([10, -3, 0.5]), q, 'map')
        item = output.obstacles[0]
        np.testing.assert_allclose(bridge.vector(item.pose.position), [8, -2, 3.5])
        np.testing.assert_allclose(bridge.vector(item.twist.linear), [0, 1, 0], atol=1e-12)
        np.testing.assert_allclose(bridge.vector(item.twist.angular), [-1, 0, 0], atol=1e-12)
        np.testing.assert_allclose(bridge.vector(item.accel.linear), [-2, 1, 0], atol=1e-12)
        np.testing.assert_allclose(item.position_covariance, [4, 0, 0, 0, 1, 0, 0, 0, 9], atol=1e-12)
        np.testing.assert_allclose(bridge.quaternion(item.pose.orientation), q)
        self.assertEqual(source, saved)
        self.assertEqual(output.header.stamp.value, source.header.stamp.value)
        self.assertEqual(output.header.frame_id, 'map')

    def test_invalid_geometry_and_covariance_rejected(self):
        for field, value in [('radius', 0.43), ('position_covariance', [-1, 0, 0, 0, 1, 0, 0, 0, 1])]:
            msg = self.sample()
            setattr(msg.obstacles[0], field, value)
            with self.subTest(field=field), self.assertRaises(ValueError):
                bridge.transform_obstacles(msg, np.zeros(3), [0, 0, 0, 1], 'map')

    def test_missing_tf_produces_no_output(self):
        node = self.adapter()
        node.buffer.lookup_transform.side_effect = bridge.tf2_ros.LookupException('world absent')
        node.callback(self.sample())
        node.publisher.publish.assert_not_called()

    def test_stale_wrong_frame_and_out_of_order_rejected(self):
        node = self.adapter()
        msg = self.sample()
        msg.header.stamp = Stamp(99)
        node.callback(msg)
        msg.header.stamp = Stamp(100)
        msg.header.frame_id = 'odom'
        node.callback(msg)
        node.publisher.publish.assert_not_called()
        msg.header.frame_id = 'world'
        node.callback(msg)
        node.callback(msg)
        self.assertEqual(node.publisher.publish.call_count, 1)

    def test_changed_frame_requires_restart(self):
        node = self.adapter()
        node.callback(self.sample())
        node.buffer.lookup_transform.return_value.transform.translation.x += 0.1
        ros.Time.now.return_value = Stamp(100.05)
        msg = self.sample()
        msg.header.stamp = Stamp(100.05)
        node.callback(msg)
        self.assertTrue(node.invalid)
        self.assertEqual(node.publisher.publish.call_count, 1)


if __name__ == '__main__':
    unittest.main()
