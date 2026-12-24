import unittest
import numpy as np
from test_visual_tracking import moving_tracker
from test_perception_v7 import normalized
from dynamic_obstacle_sim.static_free_space import FreeGrid
from dynamic_obstacle_sim.collision_monitor import validate_prediction
from dynamic_obstacle_sim.prediction_geometry import cover_execution


class ForwardTests(unittest.TestCase):
    def test_visibility(self):
        core = moving_tracker()
        core.forward_multi = True
        core.update([], 11.65)
        track = core.tracks[1]
        center = track['anchor'][:3] + .65 * track['anchor'][3:]
        for offset, depth, expected in [([0,0,3], 1., 'occluded'), ([0,0,3], 0., 'unresolved'),
                                        ([6,0,3], 1., 'out_of_fov'), ([0,0,-2], 1., 'out_of_fov')]:
            core.classify_visibility(np.full((120,160), depth), np.eye(3), center-offset, (80,80,80,60))
            o = core.predict(11.65)['obstacles'][0]
            self.assertEqual(o['tracking_state'], expected)
            self.assertTrue(o['bounded_risk'])

    def test_v4_floor(self):
        core = moving_tracker()
        core.update([], 11.6)
        core.tracks[1]['cov'] = np.diag([.21**2,.03**2,.03**2,.01,.01,.01])
        legacy = core.predict(11.6)['obstacles'][0]
        core.forward_multi = True
        pred = normalized(core.predict(11.6))
        o = pred['obstacles'][0]
        self.assertGreater(o['size'][0], o['size'][1])
        self.assertTrue(np.all(o['sizes'] >= legacy['sizes']))
        validate_prediction(cover_execution(pred,14.8),11.6)
        o['size'][1] -= .05
        with self.assertRaisesRegex(ValueError,'below_v3_floor'):
            validate_prediction(pred,11.6)

    def test_unknown(self):
        grid = FreeGrid.__new__(FreeGrid)
        grid.cells = np.zeros((8,8,8),np.int8)
        grid.origin = np.zeros(3)
        grid.shape = np.array(grid.cells.shape)
        grid.resolution = .1
        grid.cells[5] = -1
        p = np.array([.05]*3)
        self.assertAlmostEqual(grid.known_distance(p,np.array([1.,0,0])), .45)
        self.assertAlmostEqual(grid.known_distance(p,np.array([-1.,0,0])), .05)
        grid.cells = None
        with self.assertRaises(ValueError):
            grid.known_distance(p,np.ones(3))

    def test_sinusoidal_motion_spec_is_smooth_and_periodic(self):
        import math, runpy, sys, types
        from pathlib import Path
        from unittest.mock import patch
        stubs = {}
        for name in ('rospy', 'rospkg', 'gazebo_msgs', 'gazebo_msgs.msg', 'gazebo_msgs.srv',
                     'geometry_msgs', 'geometry_msgs.msg', 'std_srvs', 'std_srvs.srv',
                     'dynamic_obstacle_sim.msg'):
            if name not in sys.modules:
                m = types.ModuleType(name)
                for attr in ('ModelState', 'DeleteModel', 'SetModelState', 'SpawnModel',
                             'Vector3', 'Pose', 'Trigger', 'TriggerResponse',
                             'DynamicObstacle', 'DynamicObstacleArray'):
                    setattr(m, attr, object)
                stubs[name] = m
        with patch.dict(sys.modules, stubs):
            mod = runpy.run_path(str(Path(__file__).resolve().parents[1] /
                                     'scripts/dynamic_obstacle_generator.py'))
        MotionSpec = mod['MotionSpec']
        spec = MotionSpec(dict(id=1, model_name='p1', motion='sinusoidal',
                               start=[2.25, 0., .8], amplitude=[0., 1.5, 0.],
                               period=18., phase=0.))
        p0, v0, a0 = spec.state(0.0)
        p_q, v_q, a_q = spec.state(4.5)
        p_p, v_p, a_p = spec.state(18.0)
        self.assertAlmostEqual(p0[1], 0.0, places=6)
        self.assertAlmostEqual(v0[1], 1.5 * 2 * math.pi / 18.0, places=6)
        self.assertAlmostEqual(a0[1], 0.0, places=6)
        self.assertAlmostEqual(p_q[1], 1.5, places=6)
        self.assertAlmostEqual(v_q[1], 0.0, places=6)
        self.assertLess(a_q[1], 0.0)
        np.testing.assert_allclose(p0, p_p, atol=1e-6)
        np.testing.assert_allclose(v0, v_p, atol=1e-6)
        with self.assertRaises(ValueError):
            MotionSpec(dict(id=1, model_name='p1', motion='sinusoidal',
                            start=[2.25, 0., .8], amplitude=[0., 1.5, 0.], period=0.))

    def test_forward_multi_does_not_crush_scale_before_lateral_qp(self):
        from dynamic_obstacle_sim.candidate_refiner import Refiner
        from dynamic_obstacle_sim.collision_monitor import Spline
        r = Refiner(budget=0.2, require_static=False)
        r.tracking_mode = 'governed'
        r.nominal_speed = 0.75; r.nominal_acc = r.nominal_jerk = 0.45
        r.tracking_scale = 0.85
        r.active_set_qp = r.cautious_crossing = r.forward_multi = True
        goal = np.array([4.5, 0., 1.2])
        source = Spline(3, np.arange(-3, 64) * .2,
                        np.linspace([-0.075, 0., 1.2], [4.575, 0., 1.2], 63), 10., 1)
        state = np.array([[0.8, 0., 1.2], [0.5, 0., 0.], [0., 0., 0.]])
        r.tracking_measured = state.copy()
        offsets = np.arange(41) * .1
        pos = np.array([2.25, -0.8, 1.2])
        vel = np.array([0., 0.5, 0.])
        pred = dict(stamp=10., frame='map', valid=True, status='ready', offsets=offsets,
                    obstacles=[dict(id=1, observation=10., position=pos, velocity=vel,
                                    size=[.6, .6, 1.6], positions=pos + offsets[:, None] * vel)])
        out = r.refine(source, pred, 10., True, None, state, goal, None, 10.1, .15)
        self.assertGreater(out['tracking_reference']['applied_scale'], 0.8)
        self.assertIsNotNone(out['candidate'], msg=out.get('reason'))
        self.assertTrue(out['dynamic_verified'])
        cand = out['candidate']
        self.assertGreater(cand.evaluate(cand.end)[0] - cand.evaluate(cand.start)[0], 0.4)
