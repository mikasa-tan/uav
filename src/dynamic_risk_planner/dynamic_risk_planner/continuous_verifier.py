"""Full-I(X) continuous swept-support verifier and A4 acceptance checker (Proposal §5.1)."""

import time
from typing import Dict, List, Optional, Tuple
import numpy as np

from .types import (
    CalibratedTube,
    ObstacleHistory,
    PredictionResult,
    SceneContext,
    SpanKey,
    StaticBox,
    VerificationReport,
)
from .spline_utils import all_span_supports, bezier_span_matrices, derivative_matrix, evaluate_spline_state, geometry_flags, span_hull
from .tube_generator import span_swept_separation_margin, swept_support_upper_bound, total_inflation_margin


def _point_to_box_clearance(pts: np.ndarray, box: StaticBox) -> np.ndarray:
    """Signed distance from points (M, 3) to exterior of AABB (positive outside)."""
    lo = np.asarray(box.lo, dtype=float)
    hi = np.asarray(box.hi, dtype=float)
    dx_lo = lo - pts
    dx_hi = pts - hi
    outside_vec = np.maximum(np.maximum(dx_lo, dx_hi), 0.0)
    outside_dist = np.linalg.norm(outside_vec, axis=1)
    inside_dist = np.min(np.minimum(pts - lo, hi - pts), axis=1)
    is_inside = np.all((pts >= lo) & (pts <= hi), axis=1)
    return np.where(is_inside, -inside_dist, outside_dist)


def verify_static_boxes(
    ctrl: np.ndarray,
    supports: Tuple[Tuple[Tuple[float, float], Tuple[int, ...]], ...],
    static_boxes: Tuple[StaticBox, ...],
    inflation: float,
) -> bool:
    """Conservative convex-hull separating axis check against every static AABB."""
    if not static_boxes:
        return True
    for _, js in supports:
        hull_pts = ctrl[list(js)]
        for box in static_boxes:
            lo = np.asarray(box.lo, dtype=float) - inflation
            hi = np.asarray(box.hi, dtype=float) + inflation
            # Separating axis along X, Y, or Z guarantees hull misses inflated AABB.
            separated = False
            for d in range(3):
                if float(np.max(hull_pts[:, d])) <= lo[d] or float(np.min(hull_pts[:, d])) >= hi[d]:
                    separated = True
                    break
            if not separated:
                return False
    return True


def verify_candidate(
    ctrl: Optional[np.ndarray],
    scene: SceneContext,
    prediction: PredictionResult,
    calibrated: Optional[CalibratedTube],
    normals: Dict[SpanKey, np.ndarray],
    elapsed_s: float,
    expected_rule_sha: Optional[str] = None,
    check_swept_dynamic: bool = True,
    tol: float = 1e-4,
    geometry: str = "swept",
) -> VerificationReport:
    """Executable Accept check in Proposal §5.1 order:
    1. Certificate hash & finiteness
    2. Observation age & execution timing
    3. Static free-space domain
    4. ALL I(X) obstacle-span swept continuous separation (never pruned!)
    5. Per-axis velocity/acceleration derivative control points & initial C2 continuity
    6. Compute deadline
    """
    t_begin = time.perf_counter()

    # 1. Certificate check
    cert_ok = (
        calibrated is not None
        and np.isfinite(calibrated.q_joint)
        and calibrated.q_joint >= 0.0
        and (expected_rule_sha is None or calibrated.rule_sha256 == expected_rule_sha)
        and set(calibrated.all_keys) == set(prediction.all_keys)
    )
    if not cert_ok or ctrl is None or not np.all(np.isfinite(ctrl)):
        return VerificationReport(
            accepted=False,
            reason="cert_invalid_or_no_ctrl",
            dynamic_ok=False,
            static_ok=False,
            dynamics_ok=False,
            initial_c2_ok=False,
            timing_ok=(elapsed_s <= scene.deadline_s),
            cert_ok=cert_ok,
            max_vel_axis=float("inf"),
            max_acc_axis=float("inf"),
            min_dynamic_margin=float("-inf"),
            checked_pairs=0,
            verify_ms=(time.perf_counter() - t_begin) * 1000.0,
        )

    knots = np.asarray(scene.knots, dtype=float)
    degree = scene.degree
    supports = all_span_supports(knots, degree)
    obs_map = {o.obstacle_id: o for o in scene.obstacles}

    # 2. Timing & observation age
    obs_age_ok = True
    for obs in scene.obstacles:
        if not obs.obs_times or (0.0 - obs.obs_times[-1]) > scene.max_obs_age + 1e-9:
            obs_age_ok = False
    timing_ok = (elapsed_s <= scene.deadline_s + 1e-9) and obs_age_ok

    # 3. Static domain
    static_inflation = scene.robot_radius + scene.tracking_error_bound + scene.geo_margin
    static_ok = verify_static_boxes(ctrl, supports, scene.static_boxes, static_inflation)

    # 4. ALL I(X) dynamic swept-support check (never pruned by active set)
    min_margin = float("inf")
    failed_keys = []  # type: List[SpanKey]
    dynamic_ok = True
    checked = 0
    is_sync, bez_hull = geometry_flags(geometry)
    bez = bezier_span_matrices(knots, degree) if (check_swept_dynamic and bez_hull) else None
    if check_swept_dynamic:
        for key in prediction.all_keys:
            oid, s_idx = key
            checked += 1
            (t0, t1), js = supports[s_idx]
            p0, v0 = prediction.cv_state[oid]
            n = normals.get(key)
            if n is None:
                dynamic_ok = False
                failed_keys.append(key)
                min_margin = float("-inf")
                continue
            n_norm = float(np.linalg.norm(n))
            if n_norm < 1e-9:
                dynamic_ok = False
                failed_keys.append(key)
                min_margin = float("-inf")
                continue
            n_unit = n / n_norm
            tot_margin = total_inflation_margin(obs_map[oid], scene, calibrated.rho[key])
            H, taus = span_hull(knots, degree, t0, t1, js, bez[s_idx] if bez_hull else None, bez_hull)
            rel = H @ ctrl
            if is_sync:
                margin = float(np.min(rel @ n_unit - (p0 @ n_unit + taus * (v0 @ n_unit))) - tot_margin)
            else:
                margin = float(np.min(rel @ n_unit) - (swept_support_upper_bound(p0, v0, t0, t1, n_unit) + tot_margin))
            if margin < min_margin:
                min_margin = margin
            if margin < -tol:
                dynamic_ok = False
                failed_keys.append(key)
    else:
        min_margin = 0.0

    # 5. Per-axis velocity / acceleration derivative control points & initial C2 continuity
    n_ctrl = ctrl.shape[0]
    D1 = derivative_matrix(n_ctrl, knots, degree, 1)
    D2 = derivative_matrix(n_ctrl, knots, degree, 2)
    vel_ctrl = D1 @ ctrl
    acc_ctrl = D2 @ ctrl
    max_vel = float(np.max(np.abs(vel_ctrl)))
    max_acc = float(np.max(np.abs(acc_ctrl)))
    dynamics_ok = (max_vel <= scene.max_vel_axis + tol) and (max_acc <= scene.max_acc_axis + tol)

    p_init, v_init, a_init = evaluate_spline_state(ctrl, knots, degree, float(knots[degree]))
    c2_err = max(
        float(np.linalg.norm(p_init - np.asarray(scene.start_pos))),
        float(np.linalg.norm(v_init - np.asarray(scene.start_vel))),
        float(np.linalg.norm(a_init - np.asarray(scene.start_acc))),
    )
    initial_c2_ok = c2_err <= max(tol, 1e-3)

    accepted = cert_ok and timing_ok and static_ok and dynamic_ok and dynamics_ok and initial_c2_ok
    if accepted:
        reason = "ACCEPTED"
    elif not cert_ok:
        reason = "cert_invalid"
    elif not timing_ok:
        reason = "deadline_or_stale_obs"
    elif not initial_c2_ok:
        reason = "initial_c2_mismatch"
    elif not dynamics_ok:
        reason = "dynamics_exceeded"
    elif not static_ok:
        reason = "static_collision"
    else:
        reason = "dynamic_swept_violation"

    return VerificationReport(
        accepted=accepted,
        reason=reason,
        dynamic_ok=dynamic_ok,
        static_ok=static_ok,
        dynamics_ok=dynamics_ok,
        initial_c2_ok=initial_c2_ok,
        timing_ok=timing_ok,
        cert_ok=cert_ok,
        max_vel_axis=max_vel,
        max_acc_axis=max_acc,
        min_dynamic_margin=0.0 if min_margin == float("inf") else min_margin,
        checked_pairs=checked,
        failed_keys=tuple(failed_keys),
        verify_ms=(time.perf_counter() - t_begin) * 1000.0,
    )


def evaluate_true_continuous_collision(
    ctrl: np.ndarray,
    scene: SceneContext,
    truth_times: np.ndarray,
    truth_positions: Dict[int, np.ndarray],
) -> Tuple[bool, float]:
    """Unified continuous collision evaluator on actual future truth Y.

    Returns (collided, min_clearance_m). Used for B5 inter-sample failure measurement
    and safety accounting (never used during planning).
    """
    from scipy.interpolate import BSpline
    knots = np.asarray(scene.knots, dtype=float)
    sp = BSpline(knots, ctrl, scene.degree, extrapolate=False)
    uav_pts = sp(truth_times)
    obs_map = {o.obstacle_id: o for o in scene.obstacles}
    min_clear = float("inf")
    for oid, o_pts in truth_positions.items():
        r_sum = obs_map[oid].radius + scene.robot_radius
        clear = np.linalg.norm(uav_pts - o_pts, axis=1) - r_sum
        cmin = float(np.min(clear))
        if cmin < min_clear:
            min_clear = cmin
    if not truth_positions:
        return False, float("inf")
    return (min_clear < 0.0), min_clear
