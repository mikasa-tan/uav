"""B-spline span parsing, active basis support indices, and derivative matrices.

Strict adherence to Proposal §4.1: support control points J_s for each non-degenerate
knot span are computed from actual nonzero B-spline basis functions, never hardcoded.
"""

from typing import List, Optional, Tuple
import numpy as np
from scipy.interpolate import BSpline


def nondegenerate_spans(knots: np.ndarray, degree: int) -> List[Tuple[int, float, float]]:
    """Return list of (span_idx, t0, t1) for all non-degenerate spans in [knots[p], knots[n]]."""
    u = np.asarray(knots, dtype=float)
    n_ctrl = len(u) - degree - 1
    if n_ctrl < degree + 1:
        raise ValueError("Invalid knot vector for degree {}: len={}".format(degree, len(u)))
    spans = []
    idx = 0
    for j in range(degree, n_ctrl):
        t0, t1 = float(u[j]), float(u[j + 1])
        if t1 - t0 > 1e-12:
            spans.append((idx, t0, t1))
            idx += 1
    return spans


def support_control_points(knots: np.ndarray, degree: int, t0: float, t1: float) -> Tuple[int, ...]:
    """Return indices of all control points with nonzero B-spline basis on (t0, t1).

    For a cubic B-spline on a non-degenerate span, this yields exactly 4 indices.
    """
    u = np.asarray(knots, dtype=float)
    n_ctrl = len(u) - degree - 1
    # Sample multiple interior points to guarantee numerical certainty.
    ts = np.linspace(t0 + 1e-6 * (t1 - t0), t1 - 1e-6 * (t1 - t0), 5)
    basis_eye = BSpline(u, np.eye(n_ctrl), degree, extrapolate=False)
    vals = basis_eye(ts)  # shape (5, n_ctrl)
    active = np.any(np.abs(vals) > 1e-12, axis=0)
    return tuple(int(i) for i in np.flatnonzero(active))


def all_span_supports(knots: np.ndarray, degree: int) -> Tuple[Tuple[Tuple[float, float], Tuple[int, ...]], ...]:
    """Return tuple of ((t0, t1), support_indices) for each non-degenerate span."""
    spans = nondegenerate_spans(knots, degree)
    return tuple(((t0, t1), support_control_points(knots, degree, t0, t1)) for _, t0, t1 in spans)


def derivative_matrix(n_ctrl: int, knots: np.ndarray, degree: int, order: int) -> np.ndarray:
    """Linear matrix mapping position control points (n_ctrl,) -> order-th derivative control points."""
    if order == 0:
        return np.eye(n_ctrl, dtype=float)
    mat = np.eye(n_ctrl, dtype=float)
    u = np.asarray(knots, dtype=float).copy()
    p = degree
    for _ in range(order):
        n = mat.shape[0]
        denom = u[p + 1 : n + p] - u[1:n]
        if np.any(denom <= 1e-12):
            raise ValueError("Degenerate interior knot encountered in derivative_matrix")
        mat = p * np.diff(mat, axis=0) / denom[:, None]
        u = u[1:-1]
        p -= 1
    return mat


def bezier_span_matrices(knots: np.ndarray, degree: int = 3) -> List[np.ndarray]:
    """Per non-degenerate span, a (4, n_ctrl) matrix M_s mapping B-spline control points to the
    four Bezier control points of that span (cubic only). Bezier control abscissae are
    t0 + j*(t1-t0)/3, so a linear function of t has Bezier points equal to its values there.
    """
    if degree != 3:
        raise ValueError("bezier_span_matrices supports cubic splines only")
    u = np.asarray(knots, dtype=float)
    n_ctrl = len(u) - degree - 1
    basis = BSpline(u, np.eye(n_ctrl), degree, extrapolate=False)
    mats = []
    for _, t0, t1 in nondegenerate_spans(u, degree):
        dt = t1 - t0
        b0, b1 = basis(t0), basis(t1)
        d0, d1 = basis(t0, 1), basis(t1, 1)
        mats.append(np.vstack([b0, b0 + dt / 3.0 * d0, b1 - dt / 3.0 * d1, b1]))
    return mats


GEOMETRIES = ("swept", "swept_bez", "sync_bs", "sync")


def geometry_flags(geometry: str) -> Tuple[bool, bool]:
    """Return (is_sync, bezier_hull). 2x2 factorial: {swept, sync} x {B-spline hull, Bezier hull}.
    swept     = Scheme A of the proposal (swept-support, B-spline control-point hull)
    swept_bez = swept-support, tighter Bezier hull
    sync_bs   = same-time relative certificate, B-spline control-point hull
    sync      = Scheme B diagnostic (same-time relative certificate, Bezier hull)
    """
    if geometry not in GEOMETRIES:
        raise ValueError("geometry must be one of {}".format(GEOMETRIES))
    return geometry.startswith("sync"), geometry in ("swept_bez", "sync")


def span_hull(knots: np.ndarray, degree: int, t0: float, t1: float, js: Tuple[int, ...],
              bez_matrix: Optional[np.ndarray], bezier_hull: bool) -> Tuple[np.ndarray, np.ndarray]:
    """(H, taus): H maps all control points to the hull points of one span; taus are the abscissae at which a
    linear obstacle motion has exactly the matching hull ('control') points."""
    u = np.asarray(knots, dtype=float)
    n_ctrl = len(u) - degree - 1
    if bezier_hull:
        return bez_matrix, t0 + np.arange(4) / 3.0 * (t1 - t0)
    H = np.zeros((len(js), n_ctrl), dtype=float)
    taus = np.zeros(len(js), dtype=float)
    for r, j in enumerate(js):
        H[r, j] = 1.0
        taus[r] = (u[j + 1] + u[j + 2] + u[j + 3]) / 3.0  # Greville abscissa
    return H, taus


def evaluate_spline_state(ctrl: np.ndarray, knots: np.ndarray, degree: int, t: float) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Evaluate (pos, vel, acc) of a 3D B-spline at time t."""
    u = np.asarray(knots, dtype=float)
    t_clamped = float(np.clip(t, u[degree], u[len(ctrl)]))
    sp = BSpline(u, ctrl, degree, extrapolate=False)
    pos = np.asarray(sp(t_clamped), dtype=float)
    vel = np.asarray(sp(t_clamped, 1), dtype=float)
    acc = np.asarray(sp(t_clamped, 2), dtype=float)
    return pos, vel, acc


def uniform_clamped_knots(horizon: float, num_spans: int, degree: int = 3) -> np.ndarray:
    """Build a standard uniform non-degenerate knot vector covering [0, horizon]."""
    dt = float(horizon) / float(num_spans)
    return np.arange(-degree, num_spans + degree + 1, dtype=float) * dt


def fit_nominal_q0(
    start_pos: np.ndarray,
    start_vel: np.ndarray,
    start_acc: np.ndarray,
    goal_pos: np.ndarray,
    knots: np.ndarray,
    degree: int,
) -> np.ndarray:
    """Generate a smooth nominal cubic B-spline Q^0 matching initial (p, v, a) and reaching goal_pos."""
    n_ctrl = len(knots) - degree - 1
    t0 = float(knots[degree])
    t1 = float(knots[n_ctrl])
    T = t1 - t0
    ts = np.linspace(t0, t1, n_ctrl * 2)
    tau = (ts - t0) / T

    # Quintic Hermite blend from start (p0, v0, a0) to goal (pg, 0, 0)
    h0 = 1.0 - 10.0 * tau**3 + 15.0 * tau**4 - 6.0 * tau**5
    h1 = (tau - 6.0 * tau**3 + 8.0 * tau**4 - 3.0 * tau**5) * T
    h2 = (0.5 * tau**2 - 1.5 * tau**3 + 1.5 * tau**4 - 0.5 * tau**5) * (T**2)
    hg = 10.0 * tau**3 - 15.0 * tau**4 + 6.0 * tau**5
    pts = (
        h0[:, None] * start_pos[None, :]
        + h1[:, None] * start_vel[None, :]
        + h2[:, None] * start_acc[None, :]
        + hg[:, None] * goal_pos[None, :]
    )
    basis = BSpline(knots, np.eye(n_ctrl), degree, extrapolate=False)
    B = basis(ts)
    # Solve constrained least squares keeping exact initial C2 derivatives.
    d0 = basis(t0, 0)
    d1 = basis(t0, 1)
    d2 = basis(t0, 2)
    E = np.vstack([d0, d1, d2])
    rhs_e = np.vstack([start_pos, start_vel, start_acc])

    # KKT system for min ||B Q - pts||^2 s.t. E Q = rhs_e
    M = 2.0 * (B.T @ B) + 1e-6 * np.eye(n_ctrl)
    KKT = np.block([[M, E.T], [E, np.zeros((3, 3))]])
    rhs = np.vstack([2.0 * (B.T @ pts), rhs_e])
    sol = np.linalg.solve(KKT, rhs)
    return sol[:n_ctrl]
