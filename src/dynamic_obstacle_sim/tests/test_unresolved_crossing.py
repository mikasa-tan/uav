"""605139765ba7 release 696, online inputs only. No simulator state."""
import base64
import json
from pathlib import Path
from types import SimpleNamespace
import unittest
import zlib

import numpy as np
from dynamic_obstacle_sim.candidate_refiner import Refiner, Spline, span_matrices
from dynamic_obstacle_sim.static_free_space import FreeGrid
from dynamic_obstacle_sim.tracking_reference import nominal_bounds


def curve(d):
    return Spline(d['order'], d['knots'], d['points'], d['start'], d['id'])


class UnresolvedCrossing(unittest.TestCase):
    def setUp(self):
        d = json.loads(Path(__file__).with_name('blind_605_696.json').read_text())
        p = d['prediction']
        p['offsets'] = np.asarray(p['offsets'])
        for o in p['obstacles']:
            for k, v in o.items():
                if isinstance(v, list):
                    o[k] = np.asarray(v)
        self.pred, self.d = p, d
        self.state, self.goal = np.array(d['state']), np.array(d['goal'])
        self.lost, self.other = p['obstacles']
        self.r = r = Refiner(budget=.075, require_static=True, feasible_reference=False)
        r.forward_multi = r.active_set_qp = r.cautious_crossing = r.known_braking = True
        r.tracking_mode = 'governed'
        r.nominal_speed, r.nominal_acc, r.nominal_jerk = .75, .45, .45
        r.tracking_scale = min(.85, d['tracking_governor']['scale'])
        r.tracking_measured = np.asarray(d['tracking_governor']['measured_state'])

    def bias(self, **kw):
        return self.r._blind_crossing_velocity(dict(self.pred, **kw), self.state, self.goal)

    def test_false_clear_still_requests_verified_qp(self):
        d = self.d
        m = SimpleNamespace(**d['grid'])
        m.header = SimpleNamespace(frame_id='map', stamp=SimpleNamespace(to_sec=lambda: d['map_stamp']))
        for k in ('cells', 'static_cells', 'pending_cells'):
            setattr(m, k, np.frombuffer(zlib.decompress(base64.b64decode(getattr(m, k))), np.int8))
        grid = FreeGrid(m, .4, .1)
        original = self.lost['sizes'].copy()
        out = self.r.refine(curve(d['source']), self.pred, d['evaluation_time'], True,
                            grid, self.state, self.goal, curve(d['previous']),
                            d['tracking_governor']['comparison_time'], .065)
        self.assertEqual(out['baseline_status'], 'NOMINAL_CLEAR')
        self.assertGreater(out['baseline_clearance'], .08)
        self.assertGreater(out['qp_count'], 0)
        self.assertLess(out['blind_exit_velocity'][1], 0)
        self.assertTrue(out['static_verified'] and out['dynamic_verified'])
        v = out['candidate']
        self.assertTrue(grid.verify(span_matrices(v), v.points)[0])
        self.assertLessEqual(out['endpoint_error'], 1e-5)
        self.assertTrue(np.all(np.asarray(nominal_bounds(v)) <= [.75001, .45001, .45001]))
        np.testing.assert_array_equal(original, self.lost['sizes'])

    def test_empty_far_or_vertical_separation(self):
        for obstacles in ([], [self.lost], [self.other],
                          [dict(self.lost, position=[9., 2., 1.]), self.other],
                          [dict(self.lost, position=[2., 1., 7.]), self.other],
                          [self.lost, dict(self.other, position=[50., -3., 1.])]):
            self.assertIsNone(self.bias(obstacles=obstacles))

    def test_no_trigger_on_fresh_stationary_or_closing(self):
        for changes in (dict(tracking_state='observed'), dict(tracking_state='coasting'),
                        dict(bounded_risk=False), dict(velocity=[0., 0., 0.]),
                        dict(velocity=[-.4, 0., 0.])):
            self.assertIsNone(self.bias(obstacles=[dict(self.lost, **changes), self.other]))

    def test_session_timeout_and_reacquisition(self):
        v = self.bias()
        self.assertIsNotNone(v)
        t = self.pred['stamp']
        expired = dict(stamp=t+.2, obstacles=[self.other],
                       retirements={self.lost['id']: dict(stamp=t+.1, reason='expired_3s')})
        np.testing.assert_equal(self.bias(**expired), v)
        self.assertIsNone(self.bias(**dict(expired, stamp=t+self.r.horizon)))
        self.bias()
        self.assertIsNone(self.bias(**dict(expired, scene_session='new')))
        self.bias()
        self.assertIsNone(self.bias(obstacles=[dict(self.lost, tracking_state='observed'), self.other]))

    def test_motion_is_equivariant_under_half_turn_and_relabelling(self):
        expected = self.bias()
        flip = np.array([-1., -1., 1.])
        self.state *= flip
        self.goal *= flip
        obs = [dict(o, id=i+40, position=o['position']*flip, velocity=o['velocity']*flip)
               for i, o in enumerate(self.pred['obstacles'])]
        np.testing.assert_allclose(self.bias(obstacles=obs), expected*flip)
