import unittest
from types import SimpleNamespace as NS
import numpy as np

from dynamic_obstacle_sim.candidate_fallback import continuation, window_spans
from dynamic_obstacle_sim.candidate_refiner import Refiner, basis, moves_without_internal_stop
from dynamic_obstacle_sim.collision_monitor import Spline
from dynamic_obstacle_sim.static_free_space import FreeGrid
from dynamic_obstacle_sim.tracking_reference import governed_reference


def _empty_grid(now=10.0, rev=1):
    cells = np.zeros((60, 40, 30), np.int8)
    return FreeGrid(
        NS(
            valid=True,
            reason='synthetic',
            header=NS(stamp=NS(to_sec=lambda: now), frame_id='map'),
            map_id='empty',
            revision=rev,
            resolution=0.2,
            origin=(-3.0, -4.0, -2.0),
            shape=cells.shape,
            cells=cells.ravel(),
        ),
        0.4,
        0.1,
    )


def _line_source(start_p=(0.0, 0.0, 1.0), goal_p=(6.0, 0.0, 1.0)):
    s0 = np.asarray(start_p, float)
    g0 = np.asarray(goal_p, float)
    return Spline(3, np.arange(-3, 64) * 0.2, np.linspace(s0 - (g0 - s0) / 60, g0 + (g0 - s0) / 60, 63), 10.0, 1)


class Mvp02FixTests(unittest.TestCase):
    def test_governed_mode_seeds_previous_certified_trajectory(self):
        r = Refiner(
            require_static=True,
            budget=0.075,
            horizon=3.0,
            lead=0.1,
            robot_radius=0.4,
            margin=0.1,
            static_margin=0.1,
            max_speed=1.0,
            max_acc=1.0,
            max_displacement=2.0,
        )
        r.tracking_mode = 'governed'
        r.nominal_speed = 0.5
        r.nominal_acc = 0.2
        r.nominal_jerk = 0.2
        goal = np.array([6.0, 0.0, 1.0])
        source = _line_source()
        state = np.array([[1.25, -0.003, 1.0], [0.47, -0.02, 0.0], [0.05, -0.05, 0.0]])
        offsets = np.arange(41) * 0.1
        v = np.array([0.0, 0.5, 0.0])

        now1 = 14.5
        p1 = np.array([3.0, -1.9448, 1.0])
        pred1 = dict(
            stamp=now1, frame='map', valid=True, status='ready', offsets=offsets,
            obstacles=[dict(id=1, observation=now1, position=p1, velocity=v, size=[0.6, 0.6, 1.6], positions=p1 + offsets[:, None] * v)],
        )
        out1 = r.refine(source, pred1, now1, True, _empty_grid(now1, 1), state, goal, None, now1 + 0.1, 0.5)
        self.assertIsNotNone(out1['candidate'], out1['reason'])

        prev = out1['candidate']
        next_state = np.array([basis(prev)(min(prev.u[3] + 0.1, prev.u[len(prev.points)]), k) @ prev.points for k in range(3)])
        now2 = 14.6
        p2 = p1 + 0.1 * v
        pred2 = dict(
            stamp=now2, frame='map', valid=True, status='ready', offsets=offsets,
            obstacles=[dict(id=1, observation=now2, position=p2, velocity=v, size=[0.6, 0.6, 1.6], positions=p2 + offsets[:, None] * v)],
        )
        out2 = r.refine(source, pred2, now2, True, _empty_grid(now2, 2), next_state, goal, prev, now2 + 0.1, 0.5)
        self.assertIsNotNone(out2['candidate'], out2['reason'])
        seed_names = [s['seed'] for s in out2.get('seed_schedule', [])]
        self.assertIn('previous', seed_names)
        self.assertIn('yield', seed_names)

    def test_near_goal_governed_no_reversal_and_continuation_float_boundary(self):
        goal = np.array([6.0, 0.0, 1.0])
        source = _line_source()
        state = np.array([[0.0, 0.0, 1.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]])
        for i in range(200):
            c, _ = governed_reference(source, 10.0 + i * 0.1, state, 3.0, goal, 0.5, 0.2, 0.2)
            self.assertTrue(moves_without_internal_stop(c, goal), f'internal stop/reversal at cycle {i}')
            state = np.array([basis(c)(min(c.u[3] + 0.1, c.u[len(c.points)]), k) @ c.points for k in range(3)])
            if np.all(np.linalg.norm(state - np.vstack([goal, np.zeros((2, 3))]), axis=1) < np.array([0.05, 0.05, 0.10])):
                break
        else:
            self.fail('governed_reference did not reach goal within 200 cycles')

        # Machine-epsilon restrict() boundary: active.start = 24.3 + 4e-15, start = 24.4 + 2e-15
        knots = np.arange(-3, 34) * 0.1
        pts = np.column_stack([np.linspace(5.6, 6.0, 33), np.zeros(33), np.ones(33)])
        active = Spline(3, knots, pts, 24.300000000000004, 1)
        start = 24.400000000000002
        r = Refiner(require_static=True, budget=0.075, horizon=3.0, lead=0.1, robot_radius=0.4, margin=0.1, static_margin=0.1)
        offsets = np.arange(41) * 0.1
        p = np.array([10.0, 0.0, 1.0])
        v = np.array([0.0, 0.5, 0.0])
        pred = dict(
            stamp=24.3, frame='map', valid=True, status='ready', offsets=offsets,
            obstacles=[dict(id=1, observation=24.3, position=p, velocity=v, size=[0.6, 0.6, 1.6], positions=p + offsets[:, None] * v)],
        )
        cont = continuation(active, start, pred, _empty_grid(24.3, 1), 24.3, r, state=None)
        self.assertEqual(cont['status'], 'CONTINUATION')
        spans = window_spans(cont['candidate'], cont['candidate'].start, cont['candidate'].start + 0.1)
        self.assertTrue(all(np.isfinite(m).all() for m, _ in spans))

        with self.assertRaises(ValueError):
            window_spans(active, active.start - 1e-4, active.start + 0.1)

    def test_fast_crossing_yield_and_behind_seeds_when_obs_faster_than_cap(self):
        r = Refiner(
            require_static=True,
            budget=0.075,
            horizon=3.0,
            lead=0.1,
            robot_radius=0.4,
            margin=0.1,
            static_margin=0.1,
            max_speed=1.0,
            max_acc=1.0,
            max_displacement=2.0,
        )
        r.tracking_mode = 'governed'
        r.nominal_speed = 0.5
        r.nominal_acc = 0.2
        r.nominal_jerk = 0.2
        goal = np.array([6.0, 0.0, 1.0])
        source = _line_source()
        # State at aligned_B conflict entry (v_obs = 0.50 > v_cap = 0.45)
        state = np.array([[0.966, 0.0, 1.0], [0.473, 0.0, 0.0], [0.0, 0.0, 0.0]])
        now = 13.8
        offsets = np.arange(41) * 0.1
        v = np.array([0.0, 0.5, 0.0])
        p = np.array([3.0, -2.29476106, 1.0])
        pred = dict(
            stamp=now, frame='map', valid=True, status='ready', offsets=offsets,
            obstacles=[dict(id=1, observation=now, position=p, velocity=v, size=[0.6, 0.6, 1.6], positions=p + offsets[:, None] * v)],
        )
        out = r.refine(source, pred, now, True, _empty_grid(now, 1), state, goal, None, now + 0.1, 0.2)
        self.assertIsNotNone(out['candidate'], out['reason'])
        self.assertTrue(out['dynamic_verified'])
        self.assertTrue(out['static_verified'])
        seed_names = [s['seed'] for s in out.get('seed_schedule', [])]
        self.assertEqual(seed_names[0], 'yield')
        self.assertEqual(out['solver_calls'][0]['seed'], 'yield')
        self.assertLess(abs(out['candidate'].points[:, 1]).max(), 0.02)

    def test_tracking_governor_velocity_and_acc_thresholds(self):
        from dynamic_obstacle_sim.tracking_reference import TrackingGovernor
        # Default Stage G thresholds unchanged
        g_def = TrackingGovernor()
        cmd = np.array([[1.0, 0.0, 1.2], [0.5, 0.0, 0.0], [0.2, 0.0, 0.0]])
        meas = np.array([[0.98, 0.0, 1.2], [0.41, 0.0, 0.0], [0.0, 0.0, 0.0]])
        out_def = g_def.update(10.0, cmd, meas)
        self.assertTrue(out_def['recovery_requested'])

        # MVP-03.1 parameterized thresholds do not false-trigger recovery on normal cruise lag
        g_mvp = TrackingGovernor(warning_pos=0.045, recovery_pos=0.085, warning_vel=0.12, recovery_vel=0.25, recovery_acc=0.5)
        out_mvp = g_mvp.update(10.0, cmd, meas)
        self.assertFalse(out_mvp['recovery_requested'])

    def test_continuation_solve_prediction_covers_full_curve_end_for_submission_change(self):
        from dynamic_obstacle_sim.prediction_geometry import cover_execution, submission_change
        knots = np.arange(-3, 34) * 0.1
        pts = np.column_stack([np.linspace(0.0, 1.5, 33), np.zeros(33), np.ones(33)])
        active = Spline(3, knots, pts, 70.9, 1)
        r = Refiner(require_static=True, budget=0.075, horizon=3.0, lead=0.1, robot_radius=0.4, margin=0.1, static_margin=0.1)
        offsets = np.linspace(0.0, 3.0, 31)
        v = np.array([0.0, 0.5, 0.0])
        p_old = np.array([2.25, -2.0, 1.0])
        pred_old = dict(
            stamp=70.85, frame='map', valid=True, status='ready', prediction_version=2, scene_session='s1',
            offsets=offsets,
            obstacles=[dict(id=1, observation=70.85, state=70.85, position=p_old, velocity=v, size=[0.6, 0.6, 1.6],
                            size_rate=[0.0, 0.0, 0.0], sizes=np.tile([0.6, 0.6, 1.6], (len(offsets), 1)),
                            tracking_state='observed', positions=p_old + offsets[:, None] * v)],
        )
        cont = continuation(active, 71.0, pred_old, _empty_grid(70.9, 1), 70.9, r, state=None)
        cand = cont['candidate']
        solve_pred = cont['solve_prediction']
        self.assertGreaterEqual(solve_pred['stamp'] + solve_pred['offsets'][-1], cand.end - 1e-8)

        p_new = p_old + 0.05 * v
        pred_new = dict(
            stamp=70.90, frame='map', valid=True, status='ready', prediction_version=2, scene_session='s1',
            offsets=offsets,
            obstacles=[dict(id=1, observation=70.90, state=70.90, position=p_new, velocity=v, size=[0.6, 0.6, 1.6],
                            size_rate=[0.0, 0.0, 0.0], sizes=np.tile([0.6, 0.6, 1.6], (len(offsets), 1)),
                            tracking_state='observed', positions=p_new + offsets[:, None] * v)],
        )
        proj_new = cover_execution(pred_new, cand.end)
        good, reason, _ = submission_change(cand, solve_pred, proj_new, 70.95, 0.5, error_bound=0.02, max_age=0.2)
        self.assertTrue(good, reason)

    def test_submission_change_fast_recheck_latency_under_5ms(self):
        import time
        from dynamic_obstacle_sim.prediction_geometry import cover_execution, submission_change
        knots = np.arange(-3, 34) * 0.1
        pts = np.column_stack([np.linspace(0.0, 1.5, 33), np.zeros(33), np.ones(33)])
        cand = Spline(3, knots, pts, 80.2, 1)
        offsets = np.linspace(0.0, 3.0, 31)
        v = np.array([0.02, 0.365, 0.0])
        p1 = np.array([2.4, -1.56, 0.8])
        pred1 = dict(
            stamp=80.10, frame='map', valid=True, status='ready', prediction_version=3, scene_session='s1',
            offsets=offsets,
            obstacles=[dict(id=2, observation=80.10, position=p1, velocity=v, size=[0.7, 0.54, 1.7],
                            size_rate=[0.19, 0.19, 0.0], size_cap=[1.3, 1.1, 1.7], tracking_state='observed',
                            positions=p1 + offsets[:, None] * v)],
        )
        p2 = p1 + 0.05 * v
        pred2 = dict(
            stamp=80.15, frame='map', valid=True, status='ready', prediction_version=3, scene_session='s1',
            offsets=offsets,
            obstacles=[dict(id=2, observation=80.15, position=p2, velocity=v, size=[0.7, 0.54, 1.7],
                            size_rate=[0.19, 0.19, 0.0], size_cap=[1.3, 1.1, 1.7], tracking_state='observed',
                            positions=p2 + offsets[:, None] * v)],
        )
        proj1 = cover_execution(pred1, cand.end)
        t0 = time.perf_counter()
        proj2 = cover_execution(pred2, cand.end)
        good, reason, detail = submission_change(cand, proj1, proj2, 80.18, 0.25, error_bound=0.026, max_age=0.2)
        dt_ms = (time.perf_counter() - t0) * 1000.0
        self.assertTrue(good, reason)
        self.assertLess(dt_ms, 5.0)
        self.assertGreater(detail['remaining_clearance'], 0.02)

    def test_submission_change_rejects_large_obstacle_jump_in_fast_refresh(self):
        from dynamic_obstacle_sim.prediction_geometry import cover_execution, submission_change
        knots = np.arange(-3, 34) * 0.1
        pts = np.column_stack([np.linspace(0.0, 1.5, 33), np.zeros(33), np.ones(33)])
        cand = Spline(3, knots, pts, 80.2, 1)
        offsets = np.linspace(0.0, 3.0, 31)
        v = np.array([0.0, 0.5, 0.0])
        p1 = np.array([2.4, -1.56, 0.8])
        pred1 = dict(
            stamp=80.10, frame='map', valid=True, status='ready', prediction_version=3, scene_session='s1',
            offsets=offsets,
            obstacles=[dict(id=2, observation=80.10, position=p1, velocity=v, size=[0.6, 0.6, 1.6],
                            size_rate=[0.0, 0.0, 0.0], size_cap=[0.6, 0.6, 1.6], tracking_state='observed',
                            positions=p1 + offsets[:, None] * v)],
        )
        # Sudden 0.5m jump must be rejected by bounded-change certificate
        p2 = p1 + np.array([-0.5, 0.0, 0.0])
        pred2 = dict(
            stamp=80.15, frame='map', valid=True, status='ready', prediction_version=3, scene_session='s1',
            offsets=offsets,
            obstacles=[dict(id=2, observation=80.15, position=p2, velocity=v, size=[0.6, 0.6, 1.6],
                            size_rate=[0.0, 0.0, 0.0], size_cap=[0.6, 0.6, 1.6], tracking_state='observed',
                            positions=p2 + offsets[:, None] * v)],
        )
        proj1 = cover_execution(pred1, cand.end)
        proj2 = cover_execution(pred2, cand.end)
        good, reason, _ = submission_change(cand, proj1, proj2, 80.18, 0.25, error_bound=0.02, max_age=0.2)
        self.assertFalse(good)
        self.assertEqual(reason, 'submission_environment_changed')

    def test_vectorized_qp_build_matrix_and_solution_equivalence(self):
        """Verify vectorized (P, q, A, l, u) and QP solution match reference loop (< 1e-10)."""
        import json, os, osqp
        from scipy import sparse
        from dynamic_obstacle_sim.candidate_refiner import (
            basis, fixed_qp_matrices, qp_structure, jerk_coordinates, derivative_matrix,
            span_matrices, span_matrices_packed, static_qp_base, _separating_normals_batch,
        )
        from dynamic_obstacle_sim.box_geometry import separating_normal, support
        from dynamic_obstacle_sim.prediction_geometry import boxes, model_breakpoints, cover_execution
        from dynamic_obstacle_sim.tracking_reference import governed_reference

        snap_path = os.path.abspath(os.path.join(
            os.path.dirname(__file__), '..', '..', '..', 'artifacts', 'Research_MVP_03_4', 'snapshots_655_658.json'
        ))
        self.assertTrue(os.path.exists(snap_path), f'Missing snapshot file: {snap_path}')
        with open(snap_path) as f:
            snaps = json.load(f)
        d = snaps['655']
        gov = d.get('tracking_governor') or {}
        source = Spline(3, tuple(float(k) for k in d['source']['knots']),
                        np.asarray(d['source']['points'], float), float(d['source']['start']), 0)
        state = np.asarray(d['state'], float)
        goal = np.asarray(d['goal'], float)
        now = float(d['evaluation_time'])
        start_time = now + 0.1
        pred = cover_execution(d['prediction'], start_time + 3.0)
        ref, _ = governed_reference(source, start_time, state, 3.0, goal, 0.75, 0.45, 0.45,
                                    float(gov.get('scale', 0.85)), gov.get('measured'))
        n = len(ref.points)
        knots_key = tuple(ref.u)
        b = basis(ref)
        d1, d2, h3, objective = fixed_qp_matrices(knots_key)
        target = ref.points.ravel()
        eq = np.array([b(ref.u[3], nu) for nu in (0, 1, 2)])
        endpoints = (eq @ ref.points).ravel()
        fixed = target.copy()
        qseed = ref.points.copy()

        # --- Reference (original loop) ---
        structure, free, _ = qp_structure(knots_key, False)
        d3 = derivative_matrix(ref, 3)
        matrices = list(structure) + [np.kron(d3, np.eye(3))]
        low = [target - 2.0, endpoints, np.full(len(d1)*3, -0.75), np.full(len(d2)*3, -0.45), np.full(len(d3)*3, -0.45)]
        high = [target + 2.0, endpoints, np.full(len(d1)*3, 0.75), np.full(len(d2)*3, 0.45), np.full(len(d3)*3, 0.45)]
        jerk, transfer, P_ref = jerk_coordinates(knots_key)
        q_ref = transfer.T @ (2 * objective @ fixed - 2 * h3 @ target)[free]
        base_a_ref = sparse.csc_matrix(np.vstack(matrices))
        base_l_ref = np.concatenate(low); base_u_ref = np.concatenate(high)
        base_shift_ref = base_a_ref @ fixed
        base_red_ref = base_a_ref[:, free].tocsc()
        base_nz_ref = np.asarray(base_red_ref.getnnz(axis=1) > 0).ravel()
        base_red_ref = base_red_ref[base_nz_ref].tocsc()
        base_rl_ref = (base_l_ref - base_shift_ref)[base_nz_ref]
        base_ru_ref = (base_u_ref - base_shift_ref)[base_nz_ref]
        spans_ref = span_matrices(ref, model_breakpoints(pred))
        rows_ref, lower_ref = [], []
        pad = 0.4 + 0.1 + 0.10
        for control, times in spans_ref:
            middle = np.array([1., 3., 3., 1.]) @ control / 8
            hull = control @ ref.points
            for o in pred['obstacles']:
                centers, sizes = boxes(pred, o, times)
                if np.any(hull.max(0) + 2.0 + pad < (centers - sizes/2).min(0)) or np.any(hull.min(0) - 2.0 - pad > (centers + sizes/2).max(0)):
                    continue
                size = sizes.max(axis=0)
                obs_mid = (centers[0] + centers[-1]) / 2
                normal = separating_normal(middle @ qseed - obs_mid, size)
                rows_ref.extend((control[:, :, None] * normal).reshape(4, -1))
                lower_ref.extend(centers @ normal + pad + support(normal, size))
        dyn_a_ref = sparse.csc_matrix(np.asarray(rows_ref).reshape(-1, n * 3))
        dyn_l_ref = np.asarray(lower_ref); dyn_u_ref = np.full(len(lower_ref), np.inf)
        sh_l_ref = dyn_l_ref - dyn_a_ref @ fixed; sh_u_ref = dyn_u_ref - dyn_a_ref @ fixed
        red_a_ref = dyn_a_ref[:, free].tocsc(); nz_ref = np.asarray(red_a_ref.getnnz(axis=1) > 0).ravel()
        A_ref = (sparse.vstack((base_red_ref, red_a_ref[nz_ref]), format='csc') @ transfer).tocsc()
        A_ref.sort_indices()
        l_ref = np.r_[base_rl_ref, sh_l_ref[nz_ref]]; u_ref = np.r_[base_ru_ref, sh_u_ref[nz_ref]]

        # --- Vectorized implementation ---
        (base_a_v, _, base_nz_v, free_v, P_v, d3_len_v,
         _, transfer_v, transfer_dense_v, base_red_jerk_v) = static_qp_base(knots_key, False, True)
        q_v = transfer_v.T @ (2 * objective @ fixed - 2 * h3 @ target)[free_v]
        controls_arr, times_arr = span_matrices_packed(ref, model_breakpoints(pred))
        hulls = np.einsum('kjn,nd->kjd', controls_arr, ref.points)
        mid_controls = np.tensordot(np.array([1., 3., 3., 1.]) / 8.0, controls_arr, axes=([0], [1]))
        o = pred['obstacles'][0]
        c_all, s_all = boxes(pred, o, times_arr.ravel())
        c_k = c_all.reshape(len(controls_arr), 4, 3); s_k = s_all.reshape(len(controls_arr), 4, 3)
        act = ~(np.any(hulls.max(axis=1) + 2.0 + pad < (c_k - s_k * 0.5).min(axis=1), axis=1)
                | np.any(hulls.min(axis=1) - 2.0 - pad > (c_k + s_k * 0.5).max(axis=1), axis=1))
        idx = np.flatnonzero(act)
        c_act = c_k[idx]; s_max = s_k[idx].max(axis=1); obs_mids = 0.5 * (c_act[:, 0] + c_act[:, -1])
        normals = _separating_normals_batch(mid_controls[idx] @ qseed - obs_mids, s_max)
        supp = np.einsum('kd,kd->k', np.abs(normals), s_max * 0.5)
        dyn_dense_v = (controls_arr[idx, :, :, None] * normals[:, None, None, :]).reshape(-1, n * 3)
        dyn_l_v = (np.einsum('kjd,kd->kj', c_act, normals) + (pad + supp)[:, None]).ravel()
        sh_l_v = dyn_l_v - dyn_dense_v @ fixed
        dyn_free_v = dyn_dense_v[:, free_v]; nz_v = np.any(dyn_free_v != 0.0, axis=1)
        A_v = sparse.vstack((base_red_jerk_v, sparse.csc_matrix(dyn_free_v[nz_v] @ transfer_dense_v)), format='csc')
        A_v.sort_indices()
        base_shift_v = base_a_v @ fixed
        l_v = np.r_[(base_l_ref - base_shift_v)[base_nz_v], sh_l_v[nz_v]]
        u_v = np.r_[(base_u_ref - base_shift_v)[base_nz_v], np.full(int(nz_v.sum()), np.inf)]

        self.assertLess(np.max(np.abs((P_ref - P_v).toarray())), 1e-12)
        self.assertLess(np.max(np.abs(q_ref - q_v)), 1e-12)
        self.assertLess(np.max(np.abs((A_ref - A_v).toarray())), 1e-10)
        self.assertLess(np.max(np.abs(l_ref - l_v)), 1e-10)
        fin = np.isfinite(u_ref)
        self.assertTrue(np.array_equal(fin, np.isfinite(u_v)))
        self.assertLess(np.max(np.abs(u_ref[fin] - u_v[fin])), 1e-10)

        # Solve both and verify optimal solution equivalence (< 1e-10)
        interior = u_ref - l_ref > 2e-4
        rl_i = l_ref + np.where(interior & np.isfinite(l_ref), 1e-4, 0.)
        ru_i = u_ref - np.where(interior & np.isfinite(u_ref), 1e-4, 0.)
        s1 = osqp.OSQP()
        s1.setup(P=P_ref, q=q_ref, A=A_ref, l=rl_i, u=ru_i, verbose=False, eps_abs=1e-6, eps_rel=0., max_iter=4000, polishing=True)
        r1 = s1.solve()
        s2 = osqp.OSQP()
        s2.setup(P=P_v, q=q_v, A=A_v, l=rl_i, u=ru_i, verbose=False, eps_abs=1e-6, eps_rel=1e-5, max_iter=4000, polishing=True,
                 rho=0.03, adaptive_rho_tolerance=2.0, adaptive_rho_interval=25)
        r2 = s2.solve()
        self.assertEqual(r1.info.status, 'solved')
        self.assertEqual(r2.info.status, 'solved')
        self.assertLess(np.max(np.abs(transfer @ r1.x - transfer_v @ r2.x)), 1e-10)

    def test_strict_warm_x_and_live_snapshot_convergence(self):
        """All 4 real live conflict snapshots from 7b5a55c926c7 converge cleanly < 20ms with qp_build < 3ms."""
        import json, os
        from dynamic_obstacle_sim.candidate_refiner import static_qp_base, relative_spans_packed

        snap_path = os.path.abspath(os.path.join(
            os.path.dirname(__file__), '..', '..', '..', 'artifacts', 'Research_MVP_03_4', 'snapshots_655_658.json'
        ))
        self.assertTrue(os.path.exists(snap_path), f'Missing snapshot file: {snap_path}')
        with open(snap_path) as f:
            snaps = json.load(f)

        # Pre-warm fixed-knot caches just like Node.__init__ does before takeoff
        warm_knots = tuple(float(k) * 0.1 for k in range(-3, 34))
        static_qp_base(warm_knots, False, True)
        relative_spans_packed(warm_knots, ())

        for seq_s in ('655', '656', '657', '658'):
            d = snaps[seq_s]
            gov = d.get('tracking_governor') or {}
            settings = d.get('settings') or {}
            refiner = Refiner(
                robot_radius=float(settings.get('radius', 0.4)),
                margin=float(settings.get('margin', 0.1)),
                max_speed=float(settings.get('max_speed', 1.0)),
                max_acc=float(settings.get('max_acc', 1.0)),
                max_displacement=float(settings.get('displacement', 2.0)),
                lead=float(settings.get('lead', 0.1)),
                horizon=float(settings.get('horizon', 3.0)),
                max_age=float(settings.get('max_age', 0.2)),
                budget=float(settings.get('budget', 0.075)),
                require_static=False,
                planning_frame=settings.get('frame', 'map'),
                feasible_reference=True,
            )
            refiner.tracking_mode = 'governed'
            refiner.nominal_speed = 0.75
            refiner.nominal_acc = 0.45
            refiner.nominal_jerk = 0.45
            refiner.tracking_scale = float(gov.get('scale', 0.85))
            refiner.tracking_measured = gov.get('measured')

            source = Spline(3, tuple(float(k) for k in d['source']['knots']),
                            np.asarray(d['source']['points'], float), float(d['source']['start']), 0)
            prev = Spline(3, tuple(float(k) for k in d['previous']['knots']),
                          np.asarray(d['previous']['points'], float), float(d['previous']['start']), 0)
            now = float(d['evaluation_time'])
            out = refiner.refine(
                source, d['prediction'], now,
                state=np.asarray(d['state'], float), goal=np.asarray(d['goal'], float),
                previous=prev, start_time=now + 0.1, alignment_confirmed=True, free_grid=None,
                timeout=0.065,
            )
            self.assertEqual(out['status'], 'DYNAMIC_CANDIDATE', f'SEQ {seq_s}: {out["reason"]}')
            self.assertTrue(out['dynamic_verified'])
            self.assertLess(out['timing_ms']['qp_build'], 3.0, f'SEQ {seq_s} qp_build={out["timing_ms"]["qp_build"]}')
            self.assertLess(out['processing_ms'], 50.0, f'SEQ {seq_s} proc_ms={out["processing_ms"]}')
            self.assertEqual(len(out['solver_calls']), 1)
            sc = out['solver_calls'][0]
            self.assertEqual(sc['status'], 'solved', f'SEQ {seq_s}: {sc}')
            self.assertLessEqual(sc['prim_res'], 1e-5)
            self.assertLess(sc['solve_time'], 0.020)
            self.assertFalse(sc['warm_x_used'], f'SEQ {seq_s} infeasible warm_x must be rejected under strict policy')


if __name__ == '__main__':
    unittest.main()
