"""Unit tests for MVP04-open-active altitude corridor, MVP03 isolation, and horizontal bypass gate."""
import json
import sys
import tempfile
import unittest
from pathlib import Path
import numpy as np

from dynamic_obstacle_sim.candidate_refiner import Refiner, Spline
from dynamic_obstacle_sim.tracking_reference import governed_reference

ROOT = Path(__file__).resolve().parents[3]
if str(ROOT / 'tools') not in sys.path:
    sys.path.insert(0, str(ROOT / 'tools'))
import sitl_report as sr


def _climbing_source(start=10.0):
    # Synthetic EGO source that tries to climb from z=1.2m up to z=2.9m over x=0..6.2m
    n = 33
    knots = np.linspace(-0.3, 3.3, n + 4)
    pts = np.zeros((n, 3))
    pts[:, 0] = np.linspace(0.0, 6.2, n)
    pts[:, 1] = 0.0
    pts[:, 2] = 1.2 + 1.7 * np.sin(np.linspace(0.0, np.pi, n))
    return Spline(3, knots, pts, start, 1)


class Mvp04HorizontalCorridorTests(unittest.TestCase):
    def test_default_refiner_has_no_z_bounds_for_mvp03_isolation(self):
        r = Refiner(budget=0.075, require_static=False)
        self.assertIsNone(r.z_bounds)

    def test_governed_reference_clamps_climbing_source_into_z_corridor(self):
        src = _climbing_source()
        state = np.array([[0.0, 0.0, 1.2], [0.25, 0.0, 0.0], [0.0, 0.0, 0.0]])
        goal = np.array([6.2, 0.0, 1.2])
        ref_unbounded, _ = governed_reference(src, 10.0, state, 3.0, goal, 0.75, 0.45, 0.45, 0.85)
        ref_bounded, _ = governed_reference(src, 10.0, state, 3.0, goal, 0.75, 0.45, 0.45, 0.85,
                                            z_bounds=(0.95, 1.55))
        self.assertGreater(float(ref_unbounded.points[:, 2].max()), 1.65)
        self.assertLessEqual(float(ref_bounded.points[:, 2].max()), 1.56)
        self.assertGreaterEqual(float(ref_bounded.points[:, 2].min()), 0.94)

    def test_qp_with_z_bounds_bypasses_tall_pillar_horizontally(self):
        d = json.loads((Path(__file__).with_name('blind_605_696.json')).read_text())
        pred = d['prediction']
        src = _climbing_source(start=pred['stamp'])
        pred['offsets'] = np.asarray(pred['offsets'])
        o = dict(pred['obstacles'][1])
        for k, v in list(o.items()):
            if isinstance(v, list):
                o[k] = np.asarray(v)
        o['position'] = np.array([2.5, -0.4, 1.2])
        o['velocity'] = np.array([0.0, 0.35, 0.0])
        o['positions'] = np.column_stack([
            np.full(len(pred['offsets']), 2.5),
            -0.4 + 0.35 * pred['offsets'],
            np.full(len(pred['offsets']), 1.2),
        ])
        pred['obstacles'] = [o]
        state = np.array([[0.8, 0.0, 1.2], [0.35, 0.0, 0.0], [0.0, 0.0, 0.0]])
        goal = np.array([6.2, 0.0, 1.2])
        r = Refiner(budget=0.075, require_static=False, feasible_reference=False)
        r.forward_multi = r.active_set_qp = r.cautious_crossing = True
        r.tracking_mode = 'governed'
        r.nominal_speed, r.nominal_acc, r.nominal_jerk = 0.75, 0.45, 0.45
        r.tracking_scale = 0.85
        r.z_bounds = (0.95, 1.55)
        out = r.refine(src, pred, pred['stamp'], True, None, state, goal)
        self.assertEqual(out['status'], 'DYNAMIC_CANDIDATE')
        pts = out['candidate'].points
        self.assertLessEqual(float(pts[:, 2].max()), 1.56)
        self.assertGreaterEqual(float(pts[:, 2].min()), 0.94)
        self.assertGreater(float(np.abs(pts[:, 1]).max()), 0.35)
        used_seeds = [c['seed'] for c in out.get('solver_calls', [])]
        self.assertNotIn('up', used_seeds)
        self.assertNotIn('down', used_seeds)

    def test_horizontal_bypass_gate_rejects_overflight_and_accepts_scurve(self):
        with tempfile.TemporaryDirectory() as td:
            run, fp = Path(td) / 'data', Path(td) / 'fp'
            run.mkdir(); fp.mkdir()
            (fp / 'mission.log').write_text('CAPTURE_EXIT 0\n')
            (fp / 'conditions.json').write_text(json.dumps({'mode': 'governed', 'xy_p_test': 2.0, 'xy_p_before': 0.95}))
            (fp / 'shutdown.json').write_text(json.dumps({'explicit_post_capture_landing': True, 'landed': True}))
            (fp / 'parameter_rollback.json').write_text(json.dumps({'restored': True, 'value': 0.95}))
            (run / 'integrity.json').write_text(json.dumps({'passed': True, 'permit_ids': [1], 'activated_ids': [1]}))
            (fp / 'generator_config.json').write_text(json.dumps({
                'seed': 42, 'start_delay': 0.5, 'duration': 40.0, 'loop': True,
                'obstacles': [
                    {'id': 1, 'motion': 'sinusoidal', 'model_name': 'o1', 'size': [.6, .6, 3.2], 'start': [2.2, 0., 1.6]},
                    {'id': 2, 'motion': 'sinusoidal', 'model_name': 'o2', 'size': [.6, .6, 3.2], 'start': [4.6, 0., 1.6]},
                ]}))
            (fp / 'generator_graph.json').write_text(json.dumps({'forbidden_subscribers': {}}))
            (fp / 'scenario.json').write_text(json.dumps({
                'name': 'T3', 'fixture': 'open_active_dual_crossing', 'generator_start_delay': 0.5,
                'obstacles': [
                    {'model': 'o1', 'static': False, 'size': [.6, .6, 3.2], 'center_map': [2.2, 0., 1.6], 'start_world': [2.2, 0., 1.6]},
                    {'model': 'o2', 'static': False, 'size': [.6, .6, 3.2], 'center_map': [4.6, 0., 1.6], 'start_world': [4.6, 0., 1.6]},
                ]}))
            base_analysis = {
                'goal': [6.2, 0.0, 1.2], 'reached_and_stopped': True, 'longest_authorized_goal_stop_s': 4.0,
                'tracking_output_count': 10, 'exact_output_matches': 10, 'activated_candidate_ids': [1],
                'unpermitted_position_command_count': 0, 'unpermitted_mavros_outputs': [],
                'permit_gaps_before_land': [], 'revocations_after_first_command': [], 'bridge_stops': [],
                'auto_land_observed_s': None, 'first_break': None,
                'ulog_required_streams': {}, 'actual_tracking_position_error_m': {'n': 10, 'p95': 0.02},
                'cycles': [{'status': 'DYNAMIC_CANDIDATE', 'published': True}],
            }
            (run / 'stage_G_analysis.json').write_text(json.dumps(base_analysis))
            base_truth = {
                'discrete_geometric_clear': True, 'obstacles': [{'model': 'o1'}, {'model': 'o2'}],
                'maximum_axis_speed_mps': 0.5, 'maximum_axis_acceleration_from_velocity_mps2': 0.4,
                'gazebo_contacts': {'covered_command_interval': True, 'maximum_message_gap_s': 0.001, 'iris_contact_count': 0},
                'uav_z_min': 1.15, 'uav_z_max': 2.88, 'uav_abs_y_max': 0.11,
            }
            (run / 'truth_geometry.json').write_text(json.dumps(base_truth))
            chk_over = sr.assess(run, fp, 'MVP04-open-active')
            self.assertFalse(chk_over['horizontal_bypass'])
            base_truth.update(uav_z_min=1.10, uav_z_max=1.35, uav_abs_y_max=0.72)
            (run / 'truth_geometry.json').write_text(json.dumps(base_truth))
            chk_ok = sr.assess(run, fp, 'MVP04-open-active')
            self.assertTrue(chk_ok['horizontal_bypass'])


if __name__ == '__main__':
    unittest.main()
