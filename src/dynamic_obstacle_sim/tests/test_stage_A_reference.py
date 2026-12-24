"""Fixed run02 dynamics inputs with independently constructed synthetic collision maps."""
import json
from pathlib import Path
import time
import types
import unittest

import numpy as np

from dynamic_obstacle_sim.candidate_refiner import Refiner, derivative_matrix, basis, fixed_qp_matrices
from dynamic_obstacle_sim.collision_monitor import Spline
from dynamic_obstacle_sim.feasible_reference import ReferenceProjector
from dynamic_obstacle_sim.static_free_space import FreeGrid

INPUTS = Path(__file__).resolve().parents[3] / 'artifacts/v7_phase05_implementation/stage0/input_12.json'


class Stamp:
    def __init__(self, value):
        self.value = value

    def to_sec(self):
        return self.value


def free_grid(stamp, blocked=False):
    shape = (100, 60, 30)
    mask = np.zeros(shape, np.uint8)
    for axis in range(3):
        region = [slice(None)] * 3
        region[axis] = slice(0, 5)
        mask[tuple(region)] = 1
        region[axis] = slice(-5, None)
        mask[tuple(region)] = 1
    if blocked:
        mask[45, :, :] = 1
    message = types.SimpleNamespace(valid=True, reason='raw_depth_evidence',
        header=types.SimpleNamespace(frame_id='map', stamp=Stamp(stamp - .1)),
        map_id='synthetic_stage_A', revision=1, resolution=.1,
        origin=(-3., -3., -.5), shape=shape, collision_schema=1, body_extent=.5,
        padding_cells=5, collision_policy='cube_unknown_allowed_crop_blocked',
        collision=mask.tobytes(), scene_session='', scene_sequence=0,
        removed_object_ids=(), separation_version=0, active_risk_ids=())
    return FreeGrid(message, .4, .1)


def curve(value):
    return Spline(value['order'], value['knots'], value['points'], value['start'], value['id']) if value else None


class ReferenceProjectionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.inputs = json.loads(INPUTS.read_text())
        assert len(cls.inputs) == 12

    def refine(self, solver, data, blocked=False):
        return solver.refine(curve(data['source']), data['prediction'], data['evaluation_time'],
            True, free_grid(data['evaluation_time'], blocked), state=data['state'],
            goal=data['goal'], previous=curve(data.get('previous')),
            start_time=data['reference']['start'])

    def test_open_map_accepts_only_fully_verified_candidates(self):
        solver = Refiner(require_static=True, budget=.5, feasible_reference=True)
        fast = 0
        for data in self.inputs:
            result = self.refine(solver, data)
            self.assertIsNotNone(result['candidate'], data['release_sequence'])
            self.assertTrue(result['static_verified'])
            self.assertTrue(result['dynamic_verified'])
            self.assertTrue(result['dynamic_report']['full_window'])
            candidate = result['candidate']
            self.assertLessEqual(np.abs(derivative_matrix(candidate, 1) @ candidate.points).max(), 1.00001)
            self.assertLessEqual(np.abs(derivative_matrix(candidate, 2) @ candidate.points).max(), 1.00001)
            state = np.asarray(data['state'])
            boundary = np.array([basis(candidate)(candidate.u[3], k) @ candidate.points for k in range(3)])
            self.assertLessEqual(np.abs(boundary - state).max(), 1e-5)
            fast += result['reason'] == 'projected_reference_passes_full_checks'
        self.assertGreaterEqual(fast, 10)

    def test_wall_blocks_projection_without_false_safe_candidate(self):
        solver = Refiner(require_static=True, budget=.5, feasible_reference=True)
        for data in self.inputs:
            result = self.refine(solver, data, blocked=True)
            self.assertIsNone(result.get('candidate'), data['release_sequence'])
            self.assertFalse(result.get('static_verified', False))

    def test_projection_updates_fixed_osqp_structure_across_knot_changes(self):
        projector = ReferenceProjector()
        chosen = [data for data in self.inputs if len(data['reference']['points']) == 33][:2]
        self.assertEqual(len(chosen), 2)
        reports = []
        for data in chosen:
            ref = curve(data['reference'])
            d1, d2, _, _ = fixed_qp_matrices(tuple(ref.u))
            _, info = projector.project(ref, d1, d2, 1., 1., time.perf_counter() + .5)
            reports.append(info)
        self.assertGreater(reports[0]['setup_ms'], 0.)
        self.assertEqual(reports[1]['setup_ms'], 0.)
        self.assertGreater(reports[1]['matrix_update_ms'], 0.)


if __name__ == '__main__':
    unittest.main()
