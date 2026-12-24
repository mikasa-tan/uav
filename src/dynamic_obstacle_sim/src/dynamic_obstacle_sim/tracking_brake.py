"""Optional nominal-motion brake, optimizing constant jerk on each 100 ms span."""
from functools import lru_cache
import time
import numpy as np
import osqp
from scipy import sparse
from dynamic_obstacle_sim.candidate_fallback import BrakeGenerator
from dynamic_obstacle_sim.rolling_reference import template
from dynamic_obstacle_sim.candidate_refiner import derivative_matrix, basis
from dynamic_obstacle_sim.collision_monitor import Spline
from dynamic_obstacle_sim.tracking_reference import from_jerks


@lru_cache(maxsize=4)
def structure(horizon):
    horizon = round(float(horizon), 9)
    knots, *_ = template(horizon)
    n = len(knots) - 4
    m = n - 3
    h = horizon / m
    transfer = np.zeros((n, m))
    for i in range(m):
        for k in range(i + 1):
            transfer[i + 3, k] = (i - k + 1) * (i - k + 2) / 2 * h**3
    curve = Spline(3, knots, np.zeros((n, 3)), 1, 0)
    d = [derivative_matrix(curve, k) for k in [1, 2]]
    terminal = np.array([basis(curve)(horizon, k) for k in [1, 2]])
    initial = np.array([basis(curve)(curve.u[3], k) for k in [0, 1, 2]])
    v, a = [row @ transfer for row in d]
    eq = terminal @ transfer
    A_dense = np.vstack((eq, v, a, np.eye(m)))
    A = sparse.csc_matrix(A_dense)
    H = v.T @ v + .02 * a.T @ a + np.eye(m) * 1e-6
    P = sparse.csc_matrix(np.triu(2 * H))
    # Mathematically equivalent diagonal variable equilibration (j = dx * z)
    # and constraint row normalization (dr * A_sc), inverse-transformed and
    # independently checked in original physical units (1e-5 tolerance).
    diag_h = np.diag(2.0 * H)
    dx = 1.0 / np.sqrt(np.maximum(diag_h, 1e-12))
    P_sc = sparse.csc_matrix(np.triu((2.0 * H) * np.outer(dx, dx)))
    A_sc_dense = A_dense * dx[None, :]
    row_norm = np.max(np.abs(A_sc_dense), axis=1)
    dr = 1.0 / np.maximum(row_norm, 1e-12)
    A_sc = sparse.csc_matrix(A_sc_dense * dr[:, None])
    # Exact linear identity for zero-jerk base control points: base = base_mat @ state
    eye3 = np.eye(3)
    base_mat = from_jerks(eye3, np.zeros((m, 3)), 1.0).points
    bv_mat = d[0] @ base_mat
    ba_mat = d[1] @ base_mat
    bnd_mat = -(terminal @ base_mat)
    q_mat = 2.0 * (v.T @ bv_mat + .02 * a.T @ ba_mat)
    return (knots, d, terminal, transfer, v, a, A, P, A_dense, base_mat,
            bv_mat, ba_mat, bnd_mat, q_mat, dx, dr, P_sc, A_sc, initial)


_ORIG_OSQP = osqp.OSQP
_ORIG_PERF_COUNTER = time.perf_counter


class TrackingBrakeGenerator(BrakeGenerator):
    def __init__(self, use_subprocess=False):
        super().__init__()
        self.last_diag = None
        self._buffers = {}
        self._last_ok = {}
        self._use_subprocess = bool(use_subprocess)
        self._sub_client = None
        # Pre-warm structure(3.0) outside the 20 ms slot deadline (workspaces set up lazily if OSQP is patched)
        structure(3.0)
        if self._use_subprocess:
            from dynamic_obstacle_sim.brake_worker_proc import SubprocessBrakeClient
            self._sub_client = SubprocessBrakeClient()

    def shutdown(self):
        if self._sub_client is not None:
            self._sub_client.shutdown()
            self._sub_client = None

    def _get_buffers(self, n_rows):
        buf = self._buffers.get(n_rows)
        if buf is None:
            buf = (np.empty(n_rows, dtype=float), np.empty(n_rows, dtype=float))
            self._buffers[n_rows] = buf
        return buf

    def generate(self, state, start, settings, deadline, max_budget=.02):
        t0_mono = time.monotonic()
        self.last_diag = None  # Early exits must never expose the previous solve.
        t0 = time.perf_counter()
        state = np.asarray(state, float)
        if state.shape != (3, 3) or not np.isfinite(state).all():
            raise ValueError('brake_invalid_state')
        h = round(min(3., float(settings.horizon)), 9)
        (knots, d, terminal, transfer, v, a, A, P, A_dense, base_mat,
         bv_mat, ba_mat, bnd_mat, q_mat, dx, dr, P_sc, A_sc, initial) = structure(h)
        m = transfer.shape[1]
        base = base_mat @ state
        base_v = bv_mat @ state
        base_a = ba_mat @ state
        boundary_all = bnd_mat @ state
        q_all = q_mat @ state
        speed = min(settings.max_speed, settings.nominal_speed)
        acc = min(settings.max_acc, settings.nominal_acc)
        acc_z = min(acc, getattr(settings,'max_acc_z',None) or acc)
        jerk = settings.nominal_jerk
        nv = base_v.shape[0]
        na = base_a.shape[0]
        lower, upper = self._get_buffers(A_dense.shape[0])
        lower[2 + nv + na:] = -jerk
        upper[2 + nv + na:] = jerk
        budget_cap = min(.02, float(max_budget))
        rem_budget = min(deadline - time.perf_counter(), budget_cap)
        deadline = t0 + rem_budget
        deadline_mono = t0_mono + rem_budget
        if (self._use_subprocess and self._sub_client is not None
                and osqp.OSQP is _ORIG_OSQP and time.perf_counter is _ORIG_PERF_COUNTER):
            try:
                jerks, diag = self._sub_client.solve(state, h, speed, acc, jerk, deadline_mono, acc_z)
                self.last_diag = diag
                self.solves += 3
            except ValueError as exc:
                if len(exc.args) >= 2 and isinstance(exc.args[1], dict):
                    self.last_diag = exc.args[1]
                    raise ValueError(exc.args[0]) from None
                raise
            # Independent original-unit residual check in main process
            for axis in range(3):
                if abs(state[1, axis]) + abs(state[2, axis]) < 1e-12:
                    continue
                lower[:2] = boundary_all[:, axis]
                upper[:2] = boundary_all[:, axis]
                lower[2:2 + nv] = -speed - base_v[:, axis]
                upper[2:2 + nv] = speed - base_v[:, axis]
                lower[2 + nv:2 + nv + na] = -(acc_z if axis==2 else acc) - base_a[:, axis]
                upper[2 + nv:2 + nv + na] = (acc_z if axis==2 else acc) - base_a[:, axis]
                residual = A_dense @ jerks[:, axis]
                if np.any(residual < lower - 1e-5) or np.any(residual > upper + 1e-5):
                    raise ValueError('tracking_brake_original_unit_residual')
            pts = base + transfer @ jerks
            if float(np.max(np.abs(terminal @ pts))) > 1e-5:
                raise ValueError('tracking_brake_terminal_residual')
            if float(np.max(np.abs(initial @ pts - state))) > 1e-5:
                raise ValueError('tracking_brake_initial_residual')
            curve = Spline(3, knots, pts, start, -1)
            rem_end = deadline_mono - time.monotonic()
            self.last_diag['remaining_ms'] = rem_end * 1000.
            self.last_diag['total_wall_ms'] = (time.monotonic() - t0_mono) * 1000.
            if rem_end < 0.:
                raise ValueError('brake_solver_budget')
            return curve
        jerks = np.zeros((m, 3))
        axes_diag = []
        t_loop = time.perf_counter()
        self.last_diag = dict(construct_ms=(t_loop - t0) * 1000., axes=axes_diag, remaining_ms=None)
        for axis in range(3):
            if abs(state[1, axis]) + abs(state[2, axis]) < 1e-12:
                axes_diag.append(dict(axis=axis, skipped=True))
                continue
            lower[:2] = boundary_all[:, axis]
            upper[:2] = boundary_all[:, axis]
            lower[2:2 + nv] = -speed - base_v[:, axis]
            upper[2:2 + nv] = speed - base_v[:, axis]
            lower[2 + nv:2 + nv + na] = -(acc_z if axis==2 else acc) - base_a[:, axis]
            upper[2 + nv:2 + nv + na] = (acc_z if axis==2 else acc) - base_a[:, axis]
            q_sc = q_all[:, axis] * dx
            l_sc = lower * dr
            u_sc = upper * dr
            key = (h, axis)
            solver = self.workspaces.get(key)
            t_su = time.perf_counter()
            if solver is None:
                mode = 'setup'
                solver = osqp.OSQP()
                solver.setup(P=P_sc, q=q_sc, A=A_sc, l=l_sc, u=u_sc, verbose=False,
                             eps_abs=1e-7, eps_rel=1e-7, max_iter=4000, polishing=True)
                self.workspaces[key] = solver
                self.setups += 1
            else:
                mode = 'update'
                solver.update(q=q_sc, l=l_sc, u=u_sc)
                if not self._last_ok.get(key, True) and hasattr(solver, 'warm_start'):
                    solver.warm_start(x=np.zeros(m), y=np.zeros(A_dense.shape[0]))
                self.updates += 1
            su_ms = (time.perf_counter() - t_su) * 1000.
            remaining = deadline - time.perf_counter()
            if remaining <= .001:
                axes_diag.append(dict(axis=axis, skipped=False, mode=mode, setup_update_ms=su_ms,
                                      remaining_ms=remaining * 1000., osqp_status='budget_pre_check'))
                self.last_diag['remaining_ms'] = remaining * 1000.
                raise ValueError('brake_solver_budget')
            solver.update_settings(time_limit=remaining)
            t_sv = time.perf_counter()
            answer = solver.solve(raise_error=False)
            sv_ms = (time.perf_counter() - t_sv) * 1000.
            self.solves += 1
            info = answer.info
            self.last_status = info.status
            ok = (info.status_val == 1 and answer.x is not None)
            self._last_ok[key] = ok
            axes_diag.append(dict(
                axis=axis, skipped=False, mode=mode, setup_update_ms=su_ms,
                remaining_ms=remaining * 1000., solve_wall_ms=sv_ms,
                osqp_solve_ms=float(getattr(info, 'solve_time', 0.0) or 0.0) * 1000.,
                osqp_run_ms=float(getattr(info, 'run_time', 0.0) or 0.0) * 1000.,
                osqp_iter=int(getattr(info, 'iter', 0) or 0),
                osqp_status=str(info.status),
            ))
            if not ok:
                self.last_diag['remaining_ms'] = (deadline - time.perf_counter()) * 1000.
                raise ValueError('tracking_brake:' + info.status)
            j_orig = answer.x * dx
            if not np.isfinite(j_orig).all():
                self.last_diag['remaining_ms'] = (deadline - time.perf_counter()) * 1000.
                raise ValueError('tracking_brake_nonfinite_solution')
            residual = A_dense @ j_orig
            if np.any(residual < lower - 1e-5) or np.any(residual > upper + 1e-5):
                self.last_diag['remaining_ms'] = (deadline - time.perf_counter()) * 1000.
                raise ValueError('tracking_brake_original_unit_residual')
            jerks[:, axis] = j_orig
        pts = base + transfer @ jerks
        # Independent terminal v/a and initial PVA checks in original physical units
        if float(np.max(np.abs(terminal @ pts))) > 1e-5:
            self.last_diag['remaining_ms'] = (deadline - time.perf_counter()) * 1000.
            raise ValueError('tracking_brake_terminal_residual')
        if float(np.max(np.abs(initial @ pts - state))) > 1e-5:
            self.last_diag['remaining_ms'] = (deadline - time.perf_counter()) * 1000.
            raise ValueError('tracking_brake_initial_residual')
        curve = Spline(3, knots, pts, start, -1)
        # Final strict 20 ms wall budget check AFTER final Spline construction and BEFORE certify
        rem_end = deadline - time.perf_counter()
        self.last_diag['remaining_ms'] = rem_end * 1000.
        if rem_end < 0.:
            raise ValueError('brake_solver_budget')
        return curve
