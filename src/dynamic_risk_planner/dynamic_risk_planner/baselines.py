"""Unified controlled baselines & refinement pipeline (Proposal A §9.1).

Methods:
  - Ours: fixed-budget dual-guided log-shape + independent joint calibration + continuous hard QP
  - B2M (primary control): fixed base shape b=c, matched proxy/final QP count & normal updates
  - B6 (key secondary control): offline log-linear feature shape trained on D_alloc dev split, independently calibrated
  - B2: cheap fixed base shape b=c + independent joint calibration
  - B1: fixed base shape b=c + grid-only scoring (no continuous compensation)
  - B3: frozen geometry/TTC heuristic shape + independent joint calibration
  - B4: simple constraint-violation feedback shape + independent joint calibration
  - B5: reuses Ours' calibrated radii rho, discrete-time collision constraints in final QP
  - B0: deterministic fixed margin (no conformal guarantee claim)
  - TruthRef: oracle true future centers (upper reference, not global optimum)
"""

import dataclasses
import time
from typing import Callable, Dict, List, Optional, Tuple
import numpy as np
from scipy.interpolate import BSpline
from scipy import sparse
import osqp

from .types import (
    CalibratedTube,
    Certificate,
    FutureTruth,
    ObstacleHistory,
    PredictionResult,
    RefinementResult,
    SceneContext,
    SpanKey,
    TubeShape,
)
from .spline_utils import all_span_supports
from .tube_generator import compute_separating_normals, swept_support_upper_bound, total_inflation_margin
from .safety_refiner import SafetyRefiner
from .tube_shape_optimizer import DualTubeShapeOptimizer, project_log_shape
from .joint_calibrator import apply_certificate
from .continuous_verifier import verify_candidate


def _base_shape(method: str, prediction: PredictionResult) -> TubeShape:
    keys = prediction.all_keys
    c = dict(prediction.base_scales)
    return TubeShape(method=method, all_keys=keys, c=c, v={k: 0.0 for k in keys}, b=dict(c))


def extract_pair_features(scene: SceneContext, prediction: PredictionResult) -> np.ndarray:
    """Extract standardized causal features phi(X, i, s) for B6 offline shape model.

    Features per (i, s) pair:
      [1.0 (intercept), t_mid/T, dist_to_q0, inv_dist, obs_speed, obs_accel_bound]
    """
    keys = prediction.all_keys
    if not keys:
        return np.zeros((0, 6), dtype=float)
    knots = np.asarray(scene.knots, dtype=float)
    supports = all_span_supports(knots, scene.degree)
    q0 = np.asarray(scene.q0, dtype=float)
    obs_map = {o.obstacle_id: o for o in scene.obstacles}
    feats = np.zeros((len(keys), 6), dtype=float)
    for idx, key in enumerate(keys):
        oid, s_idx = key
        (t0, t1), js = supports[s_idx]
        t_mid = 0.5 * (t0 + t1)
        p0, v0 = prediction.cv_state[oid]
        obs_mid = p0 + t_mid * v0
        uav_mid = np.mean(q0[list(js)], axis=0)
        dist = float(np.linalg.norm(uav_mid - obs_mid))
        speed = float(np.linalg.norm(v0))
        feats[idx] = [
            1.0,
            t_mid / max(scene.horizon, 1e-6),
            min(dist, 5.0) / 5.0,
            1.0 / (dist + 0.3),
            min(speed, 3.0) / 3.0,
            min(obs_map[oid].accel_bound, 1.0),
        ]
    return feats


class OfflineShapeB6:
    """B6: Offline log-linear shape model trained on D_alloc dev split, then frozen."""

    def __init__(self, weights: Optional[np.ndarray] = None, log_scale_max: float = 0.50) -> None:
        self.log_scale_max = float(log_scale_max)
        self.weights = np.zeros(6, dtype=float) if weights is None else np.asarray(weights, dtype=float).copy()

    def fit(
        self,
        dev_scenes: List[SceneContext],
        dev_truths: Dict[str, FutureTruth],
        predict_fn: Callable[[SceneContext], PredictionResult],
        delta_H: float = 0.05,
        sweeps: int = 4,
    ) -> np.ndarray:
        """Fit B6 weights on the `dev` split ONLY, using the exact compensated scene score and the
        exact conformal order statistic (same functions as calibration).

        Objective: q_dev(w) * proximity-weighted mean width (post-calibration effective radius).
        Coordinate search with shrinking steps; never reads q_dev / D_cert / val.
        """
        from .joint_calibrator import conformal_order_statistic, span_compensated_upper_error
        cache = []
        for sc in dev_scenes:
            pred = predict_fn(sc)
            if not pred.all_keys:
                continue
            truth = dev_truths[sc.scene_id]
            feats = extract_pair_features(sc, pred)
            c_vec = np.asarray([pred.base_scales[k] for k in pred.all_keys], dtype=float)
            u_vec = np.asarray([
                span_compensated_upper_error(pred, truth, oid, *pred.span_times[s_idx])
                for (oid, s_idx) in pred.all_keys
            ], dtype=float)
            cache.append((feats, c_vec, u_vec, feats[:, 3]))

        def loss(w: np.ndarray) -> float:
            scores, radii = [], []
            for feats, c_vec, u_vec, prox in cache:
                b = c_vec * np.exp(project_log_shape(feats @ w, self.log_scale_max))
                scores.append(float(np.max(u_vec / b)))
                radii.append(float(np.sum(prox * b) / max(np.sum(prox), 1e-6)))
            _, q, _ = conformal_order_statistic(scores, delta_H)
            if q is None:
                return float("inf")
            return float(q * np.mean(radii))

        w = np.zeros(6)
        best = loss(w)
        step = 0.4
        for _ in range(sweeps):
            for d in range(1, 6):  # intercept (index 0) is irrelevant under the zero-sum projection
                for delta in (step, -step):
                    cand = w.copy()
                    cand[d] += delta
                    val = loss(cand)
                    if val < best - 1e-12:
                        best, w = val, cand
            step *= 0.5
        self.weights = w
        self.fit_loss = best
        return w

    def compute_shape(self, scene: SceneContext, prediction: PredictionResult) -> TubeShape:
        t0 = time.perf_counter()
        keys = prediction.all_keys
        c = dict(prediction.base_scales)
        if not keys:
            return _base_shape("B6", prediction)
        feats = extract_pair_features(scene, prediction)
        raw_v = feats @ self.weights
        v_vec = project_log_shape(raw_v, self.log_scale_max)
        c_vec = np.asarray([c[k] for k in keys], dtype=float)
        b_vec = c_vec * np.exp(v_vec)
        return TubeShape(
            method="B6",
            all_keys=keys,
            c=c,
            v={k: float(v_vec[i]) for i, k in enumerate(keys)},
            b={k: float(max(b_vec[i], 1e-9)) for i, k in enumerate(keys)},
            iterations_used=0,
            solve_ms=(time.perf_counter() - t0) * 1000.0,
        )


def compute_b3_geometry_shape(scene: SceneContext, prediction: PredictionResult, log_scale_max: float = 0.50) -> TubeShape:
    """B3: Frozen current-scene TTC/distance heuristic shape (narrow closer pairs)."""
    t0 = time.perf_counter()
    keys = prediction.all_keys
    c = dict(prediction.base_scales)
    if not keys:
        return _base_shape("B3", prediction)
    knots = np.asarray(scene.knots, dtype=float)
    supports = all_span_supports(knots, scene.degree)
    q0 = np.asarray(scene.q0, dtype=float)
    raw = np.zeros(len(keys), dtype=float)
    for i, (oid, s_idx) in enumerate(keys):
        (ta, tb), js = supports[s_idx]
        p0, v0 = prediction.cv_state[oid]
        d = float(np.linalg.norm(np.mean(q0[list(js)], axis=0) - (p0 + 0.5 * (ta + tb) * v0)))
        # Negative log-scale for close pairs, positive for far pairs
        raw[i] = -1.0 / (d + 0.4)
    v_vec = project_log_shape(raw, log_scale_max)
    c_vec = np.asarray([c[k] for k in keys], dtype=float)
    b_vec = c_vec * np.exp(v_vec)
    return TubeShape(
        method="B3",
        all_keys=keys,
        c=c,
        v={k: float(v_vec[i]) for i, k in enumerate(keys)},
        b={k: float(max(b_vec[i], 1e-9)) for i, k in enumerate(keys)},
        solve_ms=(time.perf_counter() - t0) * 1000.0,
    )


def compute_b4_feedback_shape(
    scene: SceneContext,
    prediction: PredictionResult,
    refiner: SafetyRefiner,
    log_scale_max: float = 0.50,
    iterations: int = 2,
) -> Tuple[TubeShape, Dict[SpanKey, np.ndarray]]:
    """B4: Simple constraint tightness feedback (uses signed margin violation, NOT duals)."""
    t0 = time.perf_counter()
    keys = prediction.all_keys
    c = dict(prediction.base_scales)
    if not keys or not scene.q0_valid:
        return _base_shape("B4", prediction), {}
    knots = np.asarray(scene.knots, dtype=float)
    supports = all_span_supports(knots, scene.degree)
    obs_map = {o.obstacle_id: o for o in scene.obstacles}
    ctrl_ref = np.asarray(scene.q0, dtype=float)
    normals = compute_separating_normals(ctrl_ref, supports, prediction, obs_map)
    c_vec = np.asarray([c[k] for k in keys], dtype=float)
    v_vec = np.zeros(len(keys), dtype=float)
    b_vec = c_vec.copy()
    qp_count = 0
    total_iters = 0
    rec_used = False

    for _ in range(iterations):
        radii = {k: float(b_vec[i]) for i, k in enumerate(keys)}
        out = refiner.solve_qp(scene, prediction, radii, normals, ctrl_ref=ctrl_ref, allow_recovery=True)
        qp_count += 1 + int(out.recovery_used)
        total_iters += out.osqp_iters
        if out.recovery_used:
            rec_used = True
        if not out.success or out.ctrl is None:
            break
        ctrl_ref = out.ctrl
        # Tighten pairs whose realized margin is smallest (primal feedback, not dual sensitivity)
        tight = np.zeros(len(keys), dtype=float)
        for i, key in enumerate(keys):
            oid, s_idx = key
            (ta, tb), js = supports[s_idx]
            p0, v0 = prediction.cv_state[oid]
            h = swept_support_upper_bound(p0, v0, ta, tb, normals[key])
            tot = total_inflation_margin(obs_map[oid], scene, b_vec[i])
            margin = float(np.min(ctrl_ref[list(js)] @ normals[key]) - (h + tot))
            if margin < 0.05:
                tight[i] = -(0.05 - margin)
        v_vec = project_log_shape(v_vec + 2.0 * tight, log_scale_max)
        b_vec = c_vec * np.exp(v_vec)
        normals = compute_separating_normals(ctrl_ref, supports, prediction, obs_map, prev_normals=normals)

    return (
        TubeShape(
            method="B4",
            all_keys=keys,
            c=c,
            v={k: float(v_vec[i]) for i, k in enumerate(keys)},
            b={k: float(max(b_vec[i], 1e-9)) for i, k in enumerate(keys)},
            iterations_used=iterations,
            recovery_triggered=rec_used,
            qp_count=qp_count,
            total_osqp_iters=total_iters,
            solve_ms=(time.perf_counter() - t0) * 1000.0,
        ),
        normals,
    )


def solve_discrete_b5(
    scene: SceneContext,
    prediction: PredictionResult,
    calibrated: CalibratedTube,
    normals: Dict[SpanKey, np.ndarray],
    refiner: SafetyRefiner,
    samples_per_span: int = 2,
) -> Tuple[Optional[np.ndarray], bool, int, float, float]:
    """B5: Reuses Ours' calibrated radii rho, replaces swept-support constraints with discrete-time samples."""
    t_start = time.perf_counter()
    knots = np.asarray(scene.knots, dtype=float)
    q0 = np.asarray(scene.q0, dtype=float)
    n_ctrl = q0.shape[0]
    n_x = 3 * n_ctrl
    supports = all_span_supports(knots, scene.degree)
    obs_map = {o.obstacle_id: o for o in scene.obstacles}

    P_dense, q_vec, const = refiner._build_objective(scene, n_ctrl, knots)
    rows_a, rows_l, rows_u = refiner._build_base_constraints(scene, n_ctrl, knots, supports, q0)

    basis_eye = BSpline(knots, np.eye(n_ctrl), scene.degree, extrapolate=False)
    for key in prediction.all_keys:
        oid, s_idx = key
        (ta, tb), _ = supports[s_idx]
        p0, v0 = prediction.cv_state[oid]
        n = normals[key]
        n_unit = n / float(np.linalg.norm(n))
        tot_margin = total_inflation_margin(obs_map[oid], scene, calibrated.rho[key])
        ts = np.linspace(ta, tb, samples_per_span + 1)[1:] if samples_per_span == 1 else np.linspace(ta, tb, samples_per_span)
        for t in ts:
            b_row = basis_eye(float(t))
            r = np.zeros(n_x, dtype=float)
            for j in range(n_ctrl):
                r[3 * j : 3 * j + 3] = b_row[j] * n_unit
            obs_pt = p0 + float(t) * v0
            rhs = float(np.dot(n_unit, obs_pt) + tot_margin)
            rows_a.append(r)
            rows_l.append(rhs)
            rows_u.append(np.inf)

    prob = osqp.OSQP()
    prob.setup(
        P=sparse.csc_matrix(np.triu(P_dense)),
        q=q_vec,
        A=sparse.csc_matrix(np.vstack(rows_a)),
        l=np.asarray(rows_l, dtype=float),
        u=np.asarray(rows_u, dtype=float),
        verbose=False,
        eps_abs=refiner.eps_abs,
        eps_rel=refiner.eps_rel,
        max_iter=refiner.max_iter,
        polishing=True,
    )
    res = prob.solve()
    ms = (time.perf_counter() - t_start) * 1000.0
    if res.info.status in ("solved", "solved inaccurate") and res.x is not None and np.all(np.isfinite(res.x)):
        obj = float(0.5 * (res.x @ (P_dense @ res.x)) + (q_vec @ res.x) + const)
        return res.x.reshape(n_ctrl, 3), True, int(res.info.iter), ms, obj
    return None, False, int(res.info.iter), ms, float("inf")


def run_final_refinement(
    scene: SceneContext,
    prediction: PredictionResult,
    tube_shape: TubeShape,
    cert: Certificate,
    refiner: SafetyRefiner,
    init_normals: Optional[Dict[SpanKey, np.ndarray]] = None,
    max_normal_updates: int = 2,
    proxy_qp_count: int = 0,
    proxy_osqp_iters: int = 0,
    proxy_ms: float = 0.0,
    discrete_b5: bool = False,
    allow_cert_reuse: bool = False,
    solver_budget_s: float = 1.0,
) -> RefinementResult:
    """Lock final calibrated radii rho = q_joint * b and solve hard-constrained QP (NO dynamic slack)."""
    method = tube_shape.method
    t_total_start = time.perf_counter()

    if not scene.q0_valid:
        return RefinementResult(
            scene_id=scene.scene_id, method=method, accepted=False, timely=True,
            status="Q0_FAILED", reason="q0_invalid", control_points=None,
            tube_shape=tube_shape, calibrated_tube=None, verification=None,
            qp_count=proxy_qp_count, normal_updates=0, total_osqp_iters=proxy_osqp_iters,
            active_pair_count=0, total_pair_count=len(prediction.all_keys),
            proxy_ms=proxy_ms, final_qp_ms=0.0, verify_ms=0.0,
            total_ms=proxy_ms + (time.perf_counter() - t_total_start) * 1000.0,
        )

    if cert.method != method and not allow_cert_reuse:
        raise ValueError("certificate method {} != shape method {} (reuse only allowed for B5)".format(cert.method, method))
    calibrated = apply_certificate(tube_shape, cert) if cert.method == method else (
        CalibratedTube(
            method=method, q_joint=float(cert.q_joint), delta_H=cert.delta_H,
            rule_sha256=cert.rule_sha256, b=dict(tube_shape.b),
            rho={k: float(cert.q_joint * tube_shape.b[k]) for k in tube_shape.all_keys},
            all_keys=tube_shape.all_keys,
        ) if cert.status == "FINITE" and cert.q_joint is not None else None
    )
    if calibrated is None:
        return RefinementResult(
            scene_id=scene.scene_id, method=method, accepted=False, timely=True,
            status="NO_FINITE_TUBE", reason="no_finite_certificate", control_points=None,
            tube_shape=tube_shape, calibrated_tube=None, verification=None,
            qp_count=proxy_qp_count, normal_updates=0, total_osqp_iters=proxy_osqp_iters,
            active_pair_count=0, total_pair_count=len(prediction.all_keys),
            proxy_ms=proxy_ms, final_qp_ms=0.0, verify_ms=0.0,
            total_ms=proxy_ms + (time.perf_counter() - t_total_start) * 1000.0,
        )

    knots = np.asarray(scene.knots, dtype=float)
    supports = all_span_supports(knots, scene.degree)
    obs_map = {o.obstacle_id: o for o in scene.obstacles}
    ctrl_ref = np.asarray(scene.q0, dtype=float)
    normals = init_normals if init_normals else compute_separating_normals(ctrl_ref, supports, prediction, obs_map)

    if discrete_b5:
        ctrl, ok, iters, final_ms, obj = solve_discrete_b5(scene, prediction, calibrated, normals, refiner, samples_per_span=2)
        total_ms = proxy_ms + (time.perf_counter() - t_total_start) * 1000.0
        timely = (total_ms / 1000.0) <= scene.deadline_s
        ver = verify_candidate(
            ctrl, scene, prediction, calibrated, normals,
            elapsed_s=total_ms / 1000.0, check_swept_dynamic=False,
        )
        total_ms = proxy_ms + (time.perf_counter() - t_total_start) * 1000.0
        timely = total_ms <= scene.deadline_s * 1000.0
        accepted = bool(ok and ver.accepted and timely)
        status = "ACCEPTED" if accepted else ("REJECTED_TIMEOUT" if not timely else ("REJECTED_INFEASIBLE" if not ok else "REJECTED_VERIFY"))
        return RefinementResult(
            scene_id=scene.scene_id, method=method, accepted=accepted, timely=timely,
            status=status, reason=ver.reason if ok else "discrete_infeasible",
            control_points=ctrl, tube_shape=tube_shape, calibrated_tube=calibrated,
            verification=ver, qp_count=proxy_qp_count + 1, normal_updates=0,
            total_osqp_iters=proxy_osqp_iters + iters,
            active_pair_count=len(prediction.all_keys), total_pair_count=len(prediction.all_keys),
            proxy_ms=proxy_ms, final_qp_ms=final_ms, verify_ms=ver.verify_ms,
            total_ms=total_ms, objective_value=obj,
        )

    qp_count = proxy_qp_count
    total_osqp_iters = proxy_osqp_iters
    final_ms_acc = 0.0
    best_ctrl = None
    best_normals = normals
    best_obj = float("inf")
    normal_updates_done = 0

    for u in range(max_normal_updates):
        remaining_s = solver_budget_s - (proxy_ms / 1000.0) - (time.perf_counter() - t_total_start)
        if remaining_s <= 0.0:
            break
        out = refiner.solve_qp(
            scene=scene, prediction=prediction, radii=calibrated.rho,
            normals=normals, ctrl_ref=ctrl_ref, allow_recovery=False,
            time_limit_s=remaining_s,
        )
        qp_count += 1 + int(out.recovery_used)
        total_osqp_iters += out.osqp_iters
        final_ms_acc += out.solve_ms
        if out.success and out.ctrl is not None:
            best_ctrl = out.ctrl
            best_normals = dict(normals)
            best_obj = out.objective
            if u + 1 < max_normal_updates:
                ctrl_ref = out.ctrl
                normals = compute_separating_normals(ctrl_ref, supports, prediction, obs_map, prev_normals=normals)
                normal_updates_done += 1
        else:
            # Hard QP infeasible under current linearized normals: use a recovery solve ONLY as a
            # reference to re-linearize the separating normals (never accepted as the output).
            if u + 1 < max_normal_updates:
                rec = refiner.solve_qp(
                    scene=scene, prediction=prediction, radii=calibrated.rho,
                    normals=normals, ctrl_ref=ctrl_ref, allow_recovery=True,
                    time_limit_s=max(remaining_s - out.solve_ms / 1000.0, 1e-3),
                )
                qp_count += 1 + int(rec.recovery_used)
                total_osqp_iters += rec.osqp_iters
                final_ms_acc += rec.solve_ms
                if rec.success and rec.ctrl is not None:
                    ctrl_ref = rec.ctrl
                normals = compute_separating_normals(ctrl_ref, supports, prediction, obs_map, prev_normals=normals)
                normal_updates_done += 1

    elapsed_s = (proxy_ms / 1000.0) + (time.perf_counter() - t_total_start)
    # Solver is never truncated by the 90 ms report deadline; `timely` is evaluated post-hoc so that
    # geometry-valid rate and wall-clock timeliness are separable (Python latency != algorithm feasibility).
    vscene = dataclasses.replace(scene, deadline_s=max(solver_budget_s, scene.deadline_s))
    ver = verify_candidate(
        best_ctrl, vscene, prediction, calibrated, best_normals,
        elapsed_s=elapsed_s, check_swept_dynamic=True, geometry=refiner.geometry,
    )
    total_ms = elapsed_s * 1000.0 + ver.verify_ms
    timely = (total_ms / 1000.0) <= scene.deadline_s
    accepted = bool(best_ctrl is not None and ver.accepted and timely)
    if accepted:
        status = "ACCEPTED"
        reason = "ACCEPTED"
    elif not timely:
        status = "REJECTED_TIMEOUT"
        reason = "deadline_exceeded"
    elif best_ctrl is None:
        status = "REJECTED_INFEASIBLE"
        reason = "hard_qp_infeasible"
    else:
        status = "REJECTED_VERIFY"
        reason = ver.reason

    return RefinementResult(
        scene_id=scene.scene_id, method=method, accepted=accepted, timely=timely,
        status=status, reason=reason, control_points=best_ctrl,
        tube_shape=tube_shape, calibrated_tube=calibrated, verification=ver,
        qp_count=qp_count, normal_updates=normal_updates_done,
        total_osqp_iters=total_osqp_iters,
        active_pair_count=len(prediction.all_keys), total_pair_count=len(prediction.all_keys),
        proxy_ms=proxy_ms, final_qp_ms=final_ms_acc, verify_ms=ver.verify_ms,
        total_ms=total_ms, objective_value=best_obj,
    )
