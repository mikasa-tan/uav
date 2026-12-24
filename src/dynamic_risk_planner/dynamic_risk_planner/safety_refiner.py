"""Proxy QP (with dynamic-slack recovery) and final hard-constrained QP (Proposal §4.5).

Uses OSQP directly with exact lower-bound inequality dual extraction:
  OSQP standard form: l <= A x <= u
  For dynamic half-space row: n_{i,s}^T q_j >= h_{i,s}(n) + rho_{i,s} + inflation
  Active lower-bound dual satisfies y <= 0, so lambda = max(0, -y) >= 0.
"""

from dataclasses import dataclass
import time
from typing import Dict, List, Optional, Tuple
import numpy as np
import osqp
from scipy import sparse

from .types import ObstacleHistory, PredictionResult, SceneContext, SpanKey
from .spline_utils import all_span_supports, bezier_span_matrices, derivative_matrix, geometry_flags, span_hull
from .tube_generator import swept_support_upper_bound, total_inflation_margin


@dataclass
class QPSolveOutput:
    """Raw output of a single OSQP solve."""
    success: bool
    status: str
    ctrl: Optional[np.ndarray]
    objective: float
    # (obstacle_id, span_idx) -> summed dual multiplier sum_{j in J_s} lambda_{i,s,j}
    lambda_sums: Dict[SpanKey, float]
    # Recovery diagnostics
    recovery_used: bool
    slack_sum: float
    slack_saturation_ratio: float
    osqp_iters: int
    solve_ms: float


def _build_static_box_rows(
    ctrl_ref: np.ndarray,
    supports: Tuple[Tuple[Tuple[float, float], Tuple[int, ...]], ...],
    static_boxes: Tuple,
    inflation: float,
    n_ctrl: int,
) -> Tuple[List[np.ndarray], List[float], List[float]]:
    """Build deterministic separating-axis half-spaces for static AABBs using ctrl_ref."""
    rows_a = []  # type: List[np.ndarray]
    rows_l = []  # type: List[float]
    rows_u = []  # type: List[float]
    for box in static_boxes:
        lo = np.asarray(box.lo, dtype=float) - inflation
        hi = np.asarray(box.hi, dtype=float) + inflation
        center = 0.5 * (lo + hi)
        for _, js in supports:
            hull = ctrl_ref[list(js)]
            hull_mean = np.mean(hull, axis=0)
            # Pick the axis with largest normalized separation from inflated AABB
            best_axis = None
            best_side = 1.0
            best_score = -1e9
            for d in range(3):
                sep_hi = float(np.min(hull[:, d]) - hi[d])
                sep_lo = float(lo[d] - np.max(hull[:, d]))
                if sep_hi >= sep_lo:
                    if sep_hi > best_score:
                        best_score = sep_hi
                        best_axis = d
                        best_side = 1.0
                else:
                    if sep_lo > best_score:
                        best_score = sep_lo
                        best_axis = d
                        best_side = -1.0
            if best_axis is None:
                best_axis = 1
                best_side = 1.0 if hull_mean[1] >= center[1] else -1.0
            for j in js:
                r = np.zeros(3 * n_ctrl, dtype=float)
                if best_side > 0:
                    r[3 * j + best_axis] = 1.0
                    rows_a.append(r)
                    rows_l.append(float(hi[best_axis]))
                    rows_u.append(np.inf)
                else:
                    r[3 * j + best_axis] = -1.0
                    rows_a.append(r)
                    rows_l.append(float(-lo[best_axis]))
                    rows_u.append(np.inf)
    return rows_a, rows_l, rows_u


class SafetyRefiner:
    """Convex QP solver for both proxy (with recovery) and final hard-constrained refinement."""

    def __init__(
        self,
        weight_smooth: float = 1.0,
        weight_goal: float = 2.0,
        weight_ref: float = 0.5,
        recovery_kappa: float = 200.0,
        eps_abs: float = 1e-5,
        eps_rel: float = 1e-5,
        max_iter: int = 2000,
        geometry: str = "swept",
    ) -> None:
        geometry_flags(geometry)  # validates
        self.geometry = geometry
        self.weight_smooth = float(weight_smooth)
        self.weight_goal = float(weight_goal)
        self.weight_ref = float(weight_ref)
        self.recovery_kappa = float(recovery_kappa)
        self.eps_abs = float(eps_abs)
        self.eps_rel = float(eps_rel)
        self.max_iter = int(max_iter)

    def _build_objective(
        self,
        scene: SceneContext,
        n_ctrl: int,
        knots: np.ndarray,
    ) -> Tuple[np.ndarray, np.ndarray, float]:
        """Build dense (P, q, const) for J(Q) = w_s||D3 Q||^2 + w_g||E_g Q - p_g||^2 + w_r||Q - Q0||^2.

        Note OSQP minimizes 0.5 * x^T P x + q^T x.
        """
        q0 = np.asarray(scene.q0, dtype=float)
        x0 = q0.reshape(-1)
        D3 = derivative_matrix(n_ctrl, knots, scene.degree, 3)
        M_smooth = self.weight_smooth * np.kron(D3.T @ D3, np.eye(3))
        M_ref = self.weight_ref * np.eye(3 * n_ctrl)

        # Terminal goal position selector E_g at t = T
        from scipy.interpolate import BSpline
        basis_eye = BSpline(knots, np.eye(n_ctrl), scene.degree, extrapolate=False)
        e_g = basis_eye(float(knots[n_ctrl]))  # (n_ctrl,)
        E_g = np.kron(e_g[None, :], np.eye(3))  # (3, 3*n_ctrl)
        p_g = np.asarray(scene.goal_pos, dtype=float)
        M_goal = self.weight_goal * (E_g.T @ E_g)

        H = M_smooth + M_ref + M_goal
        P = 2.0 * H
        q = -2.0 * self.weight_ref * x0 - 2.0 * self.weight_goal * (E_g.T @ p_g)
        const = float(self.weight_ref * (x0 @ x0) + self.weight_goal * (p_g @ p_g))
        return P, q, const

    def _build_base_constraints(
        self,
        scene: SceneContext,
        n_ctrl: int,
        knots: np.ndarray,
        supports: Tuple[Tuple[Tuple[float, float], Tuple[int, ...]], ...],
        ctrl_ref: np.ndarray,
    ) -> Tuple[List[np.ndarray], List[float], List[float]]:
        """Initial C2 equalities, per-axis v/a bounds, and static box half-spaces."""
        from scipy.interpolate import BSpline
        basis_eye = BSpline(knots, np.eye(n_ctrl), scene.degree, extrapolate=False)
        t0 = float(knots[scene.degree])

        rows_a = []  # type: List[np.ndarray]
        rows_l = []  # type: List[float]
        rows_u = []  # type: List[float]

        # Initial C2 equalities: p(0), v(0), a(0)
        for deriv_order, target in enumerate((scene.start_pos, scene.start_vel, scene.start_acc)):
            row_b = basis_eye(t0, deriv_order)
            t_vec = np.asarray(target, dtype=float)
            for d in range(3):
                r = np.zeros(3 * n_ctrl, dtype=float)
                r[d::3] = row_b
                rows_a.append(r)
                rows_l.append(float(t_vec[d]))
                rows_u.append(float(t_vec[d]))

        # Per-axis velocity bounds on derivative control points
        D1 = derivative_matrix(n_ctrl, knots, scene.degree, 1)
        for k in range(D1.shape[0]):
            for d in range(3):
                r = np.zeros(3 * n_ctrl, dtype=float)
                r[d::3] = D1[k]
                rows_a.append(r)
                rows_l.append(-float(scene.max_vel_axis))
                rows_u.append(float(scene.max_vel_axis))

        # Per-axis acceleration bounds on derivative control points
        D2 = derivative_matrix(n_ctrl, knots, scene.degree, 2)
        for k in range(D2.shape[0]):
            for d in range(3):
                r = np.zeros(3 * n_ctrl, dtype=float)
                r[d::3] = D2[k]
                rows_a.append(r)
                rows_l.append(-float(scene.max_acc_axis))
                rows_u.append(float(scene.max_acc_axis))

        # Static obstacle separating half-spaces
        static_inf = scene.robot_radius + scene.tracking_error_bound + scene.geo_margin
        s_a, s_l, s_u = _build_static_box_rows(ctrl_ref, supports, scene.static_boxes, static_inf, n_ctrl)
        rows_a.extend(s_a)
        rows_l.extend(s_l)
        rows_u.extend(s_u)
        return rows_a, rows_l, rows_u

    def solve_qp(
        self,
        scene: SceneContext,
        prediction: PredictionResult,
        radii: Dict[SpanKey, float],
        normals: Dict[SpanKey, np.ndarray],
        active_keys: Optional[List[SpanKey]] = None,
        ctrl_ref: Optional[np.ndarray] = None,
        allow_recovery: bool = False,
        time_limit_s: Optional[float] = None,
    ) -> QPSolveOutput:
        """Solve hard QP; if allow_recovery=True and infeasible, solve dynamic-slack recovery QP."""
        t_start = time.perf_counter()
        knots = np.asarray(scene.knots, dtype=float)
        q0 = np.asarray(scene.q0, dtype=float)
        n_ctrl = q0.shape[0]
        n_x = 3 * n_ctrl
        ref = q0 if ctrl_ref is None else ctrl_ref
        supports = all_span_supports(knots, scene.degree)
        obs_map = {o.obstacle_id: o for o in scene.obstacles}

        keys_to_add = list(prediction.all_keys) if active_keys is None else list(active_keys)
        P_dense, q_vec, const = self._build_objective(scene, n_ctrl, knots)
        rows_a, rows_l, rows_u = self._build_base_constraints(scene, n_ctrl, knots, supports, ref)
        base_row_count = len(rows_a)

        # Build dynamic swept-support half-space rows
        bez = None
        dyn_row_keys = []  # type: List[SpanKey]
        dyn_rows = []  # type: List[np.ndarray]
        dyn_l = []  # type: List[float]
        for key in keys_to_add:
            oid, s_idx = key
            (t0, t1), js = supports[s_idx]
            p0, v0 = prediction.cv_state[oid]
            n = normals[key]
            n_unit = n / float(np.linalg.norm(n))
            tot_margin = total_inflation_margin(obs_map[oid], scene, radii[key])
            is_sync, bez_hull = geometry_flags(self.geometry)
            if bez is None and bez_hull:
                bez = bezier_span_matrices(knots, scene.degree)
            H, taus = span_hull(knots, scene.degree, t0, t1, js, bez[s_idx] if bez_hull else None, bez_hull)
            h_sup = swept_support_upper_bound(p0, v0, t0, t1, n_unit)
            for jj in range(H.shape[0]):
                r = np.kron(H[jj][:, None], n_unit[None, :]).reshape(-1)
                dyn_rows.append(r)
                base = float(n_unit @ (p0 + taus[jj] * v0)) if is_sync else h_sup
                dyn_l.append(float(base + tot_margin))
                dyn_row_keys.append(key)

        all_a = rows_a + dyn_rows
        all_l = np.asarray(rows_l + dyn_l, dtype=float)
        all_u = np.asarray(rows_u + [np.inf] * len(dyn_rows), dtype=float)
        A_sp = sparse.csc_matrix(np.vstack(all_a))
        P_sp = sparse.csc_matrix(np.triu(P_dense))

        osqp_kwargs = dict(
            verbose=False,
            eps_abs=self.eps_abs,
            eps_rel=self.eps_rel,
            max_iter=self.max_iter,
            polishing=True,
        )
        if time_limit_s is not None and time_limit_s > 0:
            osqp_kwargs["time_limit"] = float(time_limit_s)

        prob = osqp.OSQP()
        prob.setup(P=P_sp, q=q_vec, A=A_sp, l=all_l, u=all_u, **osqp_kwargs)
        res = prob.solve()
        total_iters = int(res.info.iter)

        solved_ok = res.info.status in ("solved", "solved inaccurate") and res.x is not None and np.all(np.isfinite(res.x))
        if solved_ok:
            ctrl = res.x.reshape(n_ctrl, 3)
            # Extract lower-bound inequality duals: lambda = max(0, -y) >= 0
            lambda_sums = {k: 0.0 for k in prediction.all_keys}
            if res.y is not None and len(dyn_row_keys) > 0:
                y_dyn = res.y[base_row_count:]
                for row_idx, key in enumerate(dyn_row_keys):
                    lam = max(0.0, float(-y_dyn[row_idx]))
                    lambda_sums[key] += lam
            obj = float(0.5 * (res.x @ (P_dense @ res.x)) + (q_vec @ res.x) + const)
            return QPSolveOutput(
                success=True,
                status=str(res.info.status),
                ctrl=ctrl,
                objective=obj,
                lambda_sums=lambda_sums,
                recovery_used=False,
                slack_sum=0.0,
                slack_saturation_ratio=0.0,
                osqp_iters=total_iters,
                solve_ms=(time.perf_counter() - t_start) * 1000.0,
            )

        if not allow_recovery or len(dyn_rows) == 0:
            return QPSolveOutput(
                success=False,
                status=str(res.info.status),
                ctrl=None,
                objective=float("inf"),
                lambda_sums={k: 0.0 for k in prediction.all_keys},
                recovery_used=False,
                slack_sum=0.0,
                slack_saturation_ratio=0.0,
                osqp_iters=total_iters,
                solve_ms=(time.perf_counter() - t_start) * 1000.0,
            )

        # Frozen proxy recovery branch (Proposal §4.5):
        # min J(Q) + kappa * sum(xi)  s.t.  n^T q_j + xi_r >= rhs_r,  xi_r >= 0
        n_s = len(dyn_rows)
        A_base = np.vstack(rows_a)
        A_dyn_x = np.vstack(dyn_rows)
        A_top = np.hstack([A_base, np.zeros((base_row_count, n_s))])
        A_mid = np.hstack([A_dyn_x, np.eye(n_s)])
        A_bot = np.hstack([np.zeros((n_s, n_x)), np.eye(n_s)])
        A_rec = sparse.csc_matrix(np.vstack([A_top, A_mid, A_bot]))

        l_rec = np.concatenate([
            np.asarray(rows_l, dtype=float),
            np.asarray(dyn_l, dtype=float),
            np.zeros(n_s, dtype=float),
        ])
        u_rec = np.concatenate([
            np.asarray(rows_u, dtype=float),
            np.full(n_s, np.inf, dtype=float),
            np.full(n_s, np.inf, dtype=float),
        ])

        P_rec = sparse.block_diag([P_sp, sparse.csc_matrix((n_s, n_s))], format="csc")
        q_rec = np.concatenate([q_vec, np.full(n_s, self.recovery_kappa, dtype=float)])

        prob_rec = osqp.OSQP()
        prob_rec.setup(P=P_rec, q=q_rec, A=A_rec, l=l_rec, u=u_rec, **osqp_kwargs)
        res_rec = prob_rec.solve()
        total_iters += int(res_rec.info.iter)

        rec_ok = res_rec.info.status in ("solved", "solved inaccurate") and res_rec.x is not None and np.all(np.isfinite(res_rec.x))
        if not rec_ok:
            return QPSolveOutput(
                success=False,
                status="recovery_" + str(res_rec.info.status),
                ctrl=None,
                objective=float("inf"),
                lambda_sums={k: 0.0 for k in prediction.all_keys},
                recovery_used=True,
                slack_sum=float("inf"),
                slack_saturation_ratio=1.0,
                osqp_iters=total_iters,
                solve_ms=(time.perf_counter() - t_start) * 1000.0,
            )

        x_sol = res_rec.x[:n_x]
        xi_sol = np.maximum(res_rec.x[n_x:], 0.0)
        ctrl = x_sol.reshape(n_ctrl, 3)
        slack_sum = float(np.sum(xi_sol))
        sat_ratio = float(np.mean(xi_sol > 1e-5))

        lambda_sums = {k: 0.0 for k in prediction.all_keys}
        if res_rec.y is not None:
            y_dyn = res_rec.y[base_row_count : base_row_count + n_s]
            for row_idx, key in enumerate(dyn_row_keys):
                lam = max(0.0, float(-y_dyn[row_idx]))
                lambda_sums[key] += lam

        obj = float(0.5 * (x_sol @ (P_dense @ x_sol)) + (q_vec @ x_sol) + const + self.recovery_kappa * slack_sum)
        return QPSolveOutput(
            success=True,
            status="recovery_" + str(res_rec.info.status),
            ctrl=ctrl,
            objective=obj,
            lambda_sums=lambda_sums,
            recovery_used=True,
            slack_sum=slack_sum,
            slack_saturation_ratio=sat_ratio,
            osqp_iters=total_iters,
            solve_ms=(time.perf_counter() - t_start) * 1000.0,
        )
