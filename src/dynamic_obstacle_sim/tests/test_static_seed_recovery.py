"""71edb73220ca solve_details and lossless, zlib-compressed voxel layers."""
import base64
import json
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
import zlib

import numpy as np

from dynamic_obstacle_sim.candidate_refiner import Refiner, Spline, span_matrices
from dynamic_obstacle_sim.static_free_space import FreeGrid
from dynamic_obstacle_sim.tracking_reference import nominal_bounds


def curve(d):
    return Spline(d['order'], d['knots'], d['points'], d['start'], d['id'])


def solve(seq, wall=False):
    d = json.loads(Path(__file__).with_name('seed71_%d.json' % seq).read_text())
    m = NS(**d['grid'])
    m.header = NS(frame_id='map', stamp=NS(to_sec=lambda: d['map_stamp']))
    for name in ('cells', 'static_cells', 'pending_cells'):
        raw = zlib.decompress(base64.b64decode(getattr(m, name)))
        setattr(m, name, np.frombuffer(raw, np.int8).copy())
    if wall:
        # Occupied slab across the entire y-z section, ahead of the start.
        i = int(np.floor((2.5 - m.origin[0]) / m.resolution))
        for layer in (m.cells, m.static_cells):
            layer.reshape(m.shape)[i, :, :] = 100
    f = FreeGrid(m, .4, .1)
    pred = d['prediction']
    pred['retirements'] = {int(k): v for k, v in pred['retirements'].items()}
    pred['offsets'] = np.array(pred['offsets'])
    for o in pred['obstacles']:
        for k, v in o.items():
            if isinstance(v, list):
                o[k] = np.array(v)
    g = d['tracking_governor']
    r = Refiner(budget=.075, require_static=True, feasible_reference=False)
    r.forward_multi = r.cautious_crossing = r.active_set_qp = r.known_braking = True
    r.tracking_mode = 'governed'
    r.nominal_speed, r.nominal_acc, r.nominal_jerk = .75, .45, .45
    r.tracking_scale = min(.85, g['scale'])
    r.tracking_measured = np.array(g['measured_state'])
    return f, r.refine(curve(d['source']), pred, d['evaluation_time'], True, f,
                       np.array(d['state']), np.array(d['goal']), curve(d['previous']),
                       g['comparison_time'], .065)


class StaticSeedRecovery(unittest.TestCase):
    def test_pending_717(self):
        f, out = solve(717)
        self.assertEqual(out['static_conflict']['layer'], 'pending')
        self.assertEqual(out['static_conflict']['voxel'], [59, 65, 9])
        self.assertEqual(out['corridor_seed'], 'fixed_c2_hull')
        self.assertGreater(out['qp_count'], 0)
        v = out['candidate']
        self.assertTrue(out['dynamic_verified'] and out['static_verified'])
        self.assertTrue(f.verify(span_matrices(v), v.points)[0])
        np.testing.assert_allclose(v.points[:3], out['reference'].points[:3], atol=1e-8)
        self.assertTrue(np.all(np.array(nominal_bounds(v)) <= [.75001, .45001, .45001]))

    def test_wall_across_717(self):
        _, out = solve(717, wall=True)
        self.assertIsNone(out['candidate'])
        self.assertEqual(out['static_conflict']['layer'], 'static')
        self.assertEqual(out['reason'], 'static_reachable_set_blocked')

    def test_blocked_722(self):
        _, out = solve(722)
        self.assertIsNone(out['candidate'])
        self.assertEqual(out['reason'], 'static_reachable_set_blocked')

    def test_blind_exit_session_and_expiry(self):
        r = Refiner()
        r.nominal_speed = .75
        state, target = np.zeros((3, 3)), np.array([5., 0., 0.])
        far = dict(id=8, position=[3., -1., 1.])
        blind = dict(id=4, tracking_state='out_of_fov', observation=1.,
                     position=[1., 2., 1.], measured_size=[.6, .6, 1.], velocity=[0., .3, 0.])
        p = dict(scene_session='a', stamp=3.9, obstacles=[blind, far])
        def bias(pred):
            return r._blind_crossing_velocity(pred, state, target)
        abreast = dict(blind, position=[.7, 2., 1.])
        self.assertIsNone(bias(dict(p, obstacles=[abreast, far])))
        self.assertLess(bias(p)[1], 0.)
        gone = dict(p, stamp=4., obstacles=[far],
                    retirements={4: dict(reason='expired_3s', stamp=4.)})
        self.assertLess(bias(gone)[1], 0.)
        self.assertIsNone(bias(dict(gone, stamp=7.)))
        bias(p)
        self.assertIsNone(bias(dict(gone, scene_session='b')))
        bias(p)
        self.assertIsNone(bias(dict(gone, retirements={})))
