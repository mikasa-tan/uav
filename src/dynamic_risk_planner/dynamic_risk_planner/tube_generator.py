"""Swept-support half-space tube geometry (Proposal A §4.4).

Strictly separates the statistical prediction tube radius rho_{i,s} from
physical inflation (r_obs + r_uav + e_track + eps_geo).
"""

from typing import Dict, Tuple
import numpy as np

from .types import ObstacleHistory, PredictionResult, SceneContext, SpanKey


def swept_support_upper_bound(
    p0: np.ndarray,
    v0: np.ndarray,
    t0: float,
    t1: float,
    normal: np.ndarray,
) -> float:
    """Compute h_{i,s}(n) = sup_{t in [t0, t1]} n^T o_hat_i(t) for CV prediction.

    For CV motion, center projection is linear in t, so the supremum over [t0, t1]
    is attained at one of the two span endpoints (Proposal §4.4).
    """
    c0 = p0 + float(t0) * v0
    c1 = p0 + float(t1) * v0
    return float(max(np.dot(normal, c0), np.dot(normal, c1)))


def total_inflation_margin(
    obs: ObstacleHistory,
    scene: SceneContext,
    rho_is: float,
) -> float:
    """Total signed clearance offset: rho_{i,s} + r_{obs,i} + r_{uav} + e_{track} + eps_{geo}."""
    return float(
        rho_is
        + obs.radius
        + scene.robot_radius
        + scene.tracking_error_bound
        + scene.geo_margin
    )


def compute_separating_normals(
    ctrl: np.ndarray,
    supports: Tuple[Tuple[Tuple[float, float], Tuple[int, ...]], ...],
    prediction: PredictionResult,
    obs_map: Dict[int, ObstacleHistory],
    prev_normals: Dict[SpanKey, np.ndarray] = None,
) -> Dict[SpanKey, np.ndarray]:
    """Compute unit separating normals n_{i,s} pointing from obstacle toward UAV span hull."""
    normals = {}  # type: Dict[SpanKey, np.ndarray]
    for key in prediction.all_keys:
        oid, s_idx = key
        (t0, t1), js = supports[s_idx]
        p0, v0 = prediction.cv_state[oid]
        mid_obs = p0 + 0.5 * (t0 + t1) * v0
        mid_uav = np.mean(ctrl[list(js)], axis=0)
        diff = mid_uav - mid_obs
        norm = float(np.linalg.norm(diff))
        if norm > 1e-6:
            n = diff / norm
        elif prev_normals is not None and key in prev_normals:
            n = prev_normals[key]
        else:
            # Deterministic perpendicular fallback in XY plane
            vel_dir = np.array([v0[0], v0[1], 0.0], dtype=float)
            vn = float(np.linalg.norm(vel_dir))
            if vn > 1e-6:
                n = np.array([-vel_dir[1] / vn, vel_dir[0] / vn, 0.0], dtype=float)
            else:
                n = np.array([0.0, 1.0, 0.0], dtype=float)
        normals[key] = n / float(np.linalg.norm(n))
    return normals


def span_swept_separation_margin(
    ctrl: np.ndarray,
    support_js: Tuple[int, ...],
    p0: np.ndarray,
    v0: np.ndarray,
    t0: float,
    t1: float,
    normal: np.ndarray,
    total_margin: float,
) -> float:
    """Minimum half-space margin over support control points j in J_s.

    >= 0 certifies that conv{q_j : j in J_s} is separated from the swept tube.
    """
    h = swept_support_upper_bound(p0, v0, t0, t1, normal)
    lhs = ctrl[list(support_js)] @ normal
    return float(np.min(lhs) - (h + total_margin))


def sync_relative_distance_min(
    ctrl: np.ndarray,
    knots: np.ndarray,
    degree: int,
    p0: np.ndarray,
    v0: np.ndarray,
    t0: float,
    t1: float,
    samples: int = 25,
) -> float:
    """Diagnostic only (Scheme B reference): synchronous minimum distance on [t0, t1]."""
    from scipy.interpolate import BSpline
    ts = np.linspace(t0, t1, samples)
    sp = BSpline(knots, ctrl, degree, extrapolate=False)
    uav_pts = sp(ts)
    obs_pts = p0[None, :] + ts[:, None] * v0[None, :]
    dists = np.linalg.norm(uav_pts - obs_pts, axis=1)
    return float(np.min(dists))
