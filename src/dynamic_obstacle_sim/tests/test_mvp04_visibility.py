"""Offline regressions from bd218 and 7575d. Geometry is test-only."""
import json
import math
from pathlib import Path
import unittest
from xml.etree import ElementTree

import numpy as np
from dynamic_obstacle_sim.candidate_refiner import Refiner, basis, first_forward_jerk
from dynamic_obstacle_sim.collision_monitor import Spline


def curve(c):
    return Spline(c['order'], c['knots'], c['points'], c['start'], c['id'])


class VisibilityTests(unittest.TestCase):
    def test_goal_bearing_keeps_both_lost_centers_inside_horizontal_fov(self):
        launch = Path(__file__).resolve().parents[1] / 'launch'
        root = ElementTree.parse(launch / 'mvp04_open_active_sitl.launch')
        params = {p.get('name'): p.get('value') for p in root.findall('param')}
        self.assertEqual(params['/dynamic_traj_server/use_view_yaw'], 'true')
        self.assertEqual(params['/ego_shadow/dynamic_candidate_refiner/use_view_yaw'],
                         '$(arg use_view_yaw)')
        self.assertEqual(root.find("arg[@name='use_view_yaw']").get('default'), 'false')
        # Measured optical-axis yaw and relative bearing at the last recheck.
        for x, y, yaw, rel in [(3.14, -.39, 61.5, -83.2), (2.93, -.65, 40., -64.2)]:
            goal_yaw = math.degrees(math.atan2(-y, 6.2 - x))
            self.assertGreater(abs(rel), 45.)
            self.assertLess(abs(yaw + rel - goal_yaw), 45.)

    def test_572_avoids_committing_unrecoverable_braking(self):
        v, a = .008, -.05
        def reserve(j):
            return v + .1*a + .005*j - min(0., a + .1*j)**2/.9
        self.assertLess(reserve(-.4499), 0.)
        self.assertGreater(reserve(first_forward_jerk(v, a, .1, .45)), 0.)
        self.assertEqual(first_forward_jerk(.3, 0., .1, .45), -.45)

    def test_564_dynamic_qp_keeps_forward_reserve(self):
        d = json.loads(Path(__file__).with_name('mvp04_bd218_564.json').read_text())
        pred = d['prediction']
        pred['offsets'] = np.asarray(pred['offsets'])
        for obs in pred['obstacles']:
            for key, val in obs.items():
                if isinstance(val, list):
                    obs[key] = np.asarray(val)
        r = Refiner(budget=.075, require_static=False, feasible_reference=False)
        r.forward_multi = r.cautious_crossing = r.active_set_qp = True
        r.z_bounds = (.95, 1.55)
        r.tracking_mode = 'governed'
        r.nominal_speed, r.nominal_acc, r.nominal_jerk = .75, .45, .45
        r.tracking_scale = min(.85, d['tracking_governor']['scale'])
        r.tracking_measured = np.array(d['tracking_governor']['measured_state'])
        result = r.refine(curve(d['source']), pred, d['evaluation_time'], True, None,
                          np.array(d['state']), np.array(d['goal']), curve(d['previous']),
                          d['candidate']['start'])
        self.assertEqual(result['status'], 'DYNAMIC_CANDIDATE', result['attempts'])
        self.assertTrue(result['dynamic_verified'])
        c = result['candidate']
        v, a = [(basis(c)(c.u[4], k) @ c.points)[0] for k in (1, 2)]
        self.assertGreaterEqual(v - min(a, 0.)**2/.9, .05 - 1e-6)
