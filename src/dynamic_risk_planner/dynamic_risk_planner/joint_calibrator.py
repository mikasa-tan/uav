"""Scene-level continuous-span joint conformal calibration (Proposal A §4.3 & §6.1).

Exact order statistic using rational arithmetic (Fraction) matching tools/research_guard.py:
  k = ceil((N + 1) * (1 - delta_H))
  If k > N => q_joint = None (NO_FINITE_TUBE); NEVER truncated to max(scores)!
"""

from datetime import datetime, timezone
from fractions import Fraction
import math
from typing import Callable, Dict, List, Optional, Tuple
import numpy as np

from .types import (
    CalibratedTube,
    Certificate,
    FutureTruth,
    PredictionResult,
    SceneContext,
    SpanKey,
    TubeShape,
)


def span_compensated_upper_error(
    prediction: PredictionResult,
    truth: FutureTruth,
    obs_id: int,
    t0: float,
    t1: float,
    grid_only: bool = False,
) -> float:
    """Compute residual error upper bound on span [t0, t1] for obstacle `obs_id`.

    - Analytic exact truth mode (truth.analytic_exact=True, grid_only=False):
      uses the same Lipschitz compensation as sampled truth.
    - Grid-only mode (B1 baseline): max over grid points in [t0, t1] with NO compensation.
    - Compensated discrete grid mode (Proposal §4.3):
      max_{tau in G_s} ||z(tau) - o_hat(tau)||_2 + L_res * d_s + eps_gt
      where d_s <= max_gap / 2 when both endpoints are included.
    """
    t_arr = np.asarray(truth.times, dtype=float)
    p_true = np.asarray(truth.positions[obs_id], dtype=float)
    p0, v0 = prediction.cv_state[obs_id]

    mask = (t_arr >= t0 - 1e-9) & (t_arr <= t1 + 1e-9)
    ts = t_arr[mask]
    ps = p_true[mask]

    if len(ts) == 0:
        raise ValueError("no measured truth sample in span")

    p_hat = p0[None, :] + ts[:, None] * v0[None, :]
    errs = np.linalg.norm(ps - p_hat, axis=1)
    max_grid_err = float(np.max(errs))

    if grid_only:
        return max_grid_err

    # An unsampled endpoint has only a one-sided neighbour.
    d_s = max(ts[0] - t0, t1 - ts[-1], 0.5 * np.max(np.diff(ts), initial=0.0))
    l_res, eps_gt = truth.lipschitz_bounds[obs_id]
    if not (0 <= l_res < math.inf and 0 <= eps_gt < math.inf):
        raise ValueError("invalid compensation bounds")
    # Same compensated bound for analytic and grid truth (Proposal §4.3).
    return float(max_grid_err + l_res * d_s + eps_gt)


def scene_joint_score(
    prediction: PredictionResult,
    truth: FutureTruth,
    tube_shape: TubeShape,
    grid_only: bool = False,
) -> Tuple[float, Dict[SpanKey, float]]:
    """Compute S_n = max_{(i,s) in I(X_n)} (upper_{i,s} / b_{i,s}).

    Empty I(X_n) returns score 0.0 by Proposal §4.2 convention.
    """
    if len(tube_shape.all_keys) == 0:
        return 0.0, {}

    uppers = {}  # type: Dict[SpanKey, float]
    max_ratio = 0.0
    for key in tube_shape.all_keys:
        oid, s_idx = key
        t0, t1 = prediction.span_times[s_idx]
        b_val = float(tube_shape.b[key])
        if not math.isfinite(b_val) or b_val <= 0.0:
            raise ValueError("Invalid non-positive tube width b={} for key={}".format(b_val, key))
        upper = span_compensated_upper_error(prediction, truth, oid, t0, t1, grid_only=grid_only)
        uppers[key] = upper
        ratio = upper / b_val
        if ratio > max_ratio:
            max_ratio = ratio
    return float(max_ratio), uppers


def conformal_order_statistic(scores: List[float], delta_H: float) -> Tuple[int, Optional[float], str]:
    """Compute exact finite-sample conformal quantile (Proposal §4.3).

    Returns (k, q_joint_or_None, status).
    When k > N, q_joint is None and status == 'NO_FINITE_TUBE'.
    """
    if not (0.0 < delta_H < 1.0):
        raise ValueError("delta_H must be in (0, 1)")
    N = len(scores)
    k = math.ceil((N + 1) * (1 - Fraction(str(delta_H))))
    if k <= 0:
        raise ValueError("Invalid order statistic k={}".format(k))
    if k > N:
        return int(k), None, "NO_FINITE_TUBE"
    ordered = sorted(float(s) for s in scores)
    return int(k), float(ordered[k - 1]), "FINITE"


def calibrate_method(
    method: str,
    scenes: List[SceneContext],
    truths: Dict[str, FutureTruth],
    predict_fn: Callable[[SceneContext], PredictionResult],
    shape_fn: Callable[[SceneContext, PredictionResult], TubeShape],
    delta_H: float,
    rule_sha256: str,
    manifest_sha256: str = "",
    grid_only: bool = False,
) -> Tuple[Certificate, List[float], Dict[str, Dict[SpanKey, Dict[str, float]]]]:
    """Replay frozen width rule on each scene using ONLY X, then read Y to score.

    Returns (Certificate, scene_scores, replay_scenes_dict_for_research_guard).
    """
    scores = []  # type: List[float]
    replay_scenes = {}  # type: Dict[str, Dict[SpanKey, Dict[str, float]]]

    for scene in scenes:
        # Strict isolation: predict_fn and shape_fn receive ONLY scene (X)
        pred = predict_fn(scene)
        shape = shape_fn(scene, pred)
        # Only now read future truth Y to compute compensated residual upper bound
        truth = truths[scene.scene_id]
        s_n, uppers = scene_joint_score(pred, truth, shape, grid_only=grid_only)
        scores.append(s_n)
        replay_scenes[scene.scene_id] = {
            k: {"upper": float(uppers[k]), "b": float(shape.b[k])}
            for k in shape.all_keys
        }

    N = len(scores)
    k, q_joint, status = conformal_order_statistic(scores, delta_H)
    summary = {}  # type: Dict[str, float]
    if N > 0:
        arr = np.asarray(scores, dtype=float)
        summary = {
            "min": float(np.min(arr)),
            "median": float(np.median(arr)),
            "p90": float(np.percentile(arr, 90)),
            "p95": float(np.percentile(arr, 95)),
            "max": float(np.max(arr)),
        }

    cert = Certificate(
        kind="DEVELOPMENT_ONLY",
        formal=False,
        method=method,
        delta_H=float(delta_H),
        N=N,
        k=k,
        q_joint=q_joint,
        status=status,
        rule_sha256=rule_sha256,
        manifest_sha256=manifest_sha256,
        scores_summary=summary,
        raw_dict={
            "kind": "DEVELOPMENT_ONLY",
            "formal": False,
            "method": method,
            "delta_H": float(delta_H),
            "N": N,
            "k": k,
            "q_joint": q_joint,
            "status": status,
            "rule_sha256": rule_sha256,
            "manifest_sha256": manifest_sha256,
            "issued": datetime.now(timezone.utc).isoformat(),
            "scores_summary": summary,
        },
    )
    return cert, scores, replay_scenes


def apply_certificate(
    tube_shape: TubeShape,
    cert: Certificate,
) -> Optional[CalibratedTube]:
    """Multiply frozen relative widths b_{i,s} by certified q_joint.

    Returns None if certificate is NO_FINITE_TUBE or method mismatches.
    """
    if cert.status != "FINITE" or cert.q_joint is None or not math.isfinite(cert.q_joint):
        return None
    if cert.method != tube_shape.method:
        raise ValueError("Certificate method {} != tube shape method {}".format(cert.method, tube_shape.method))
    rho = {k: float(cert.q_joint * tube_shape.b[k]) for k in tube_shape.all_keys}
    return CalibratedTube(
        method=tube_shape.method,
        q_joint=float(cert.q_joint),
        delta_H=float(cert.delta_H),
        rule_sha256=cert.rule_sha256,
        b=dict(tube_shape.b),
        rho=rho,
        all_keys=tube_shape.all_keys,
    )


def evaluate_horizon_coverage(
    scenes: List[SceneContext],
    truths: Dict[str, FutureTruth],
    predict_fn: Callable[[SceneContext], PredictionResult],
    shape_fn: Callable[[SceneContext, PredictionResult], TubeShape],
    cert: Certificate,
    grid_only: bool = False,
) -> Dict[str, float]:
    """Evaluate empirical single-horizon joint coverage on held-out scenes."""
    if cert.status != "FINITE" or cert.q_joint is None:
        return {"n": len(scenes), "covered_rate": 0.0, "q_joint": float("inf")}
    covered = 0
    for scene in scenes:
        pred = predict_fn(scene)
        shape = shape_fn(scene, pred)
        truth = truths[scene.scene_id]
        s_n, _ = scene_joint_score(pred, truth, shape, grid_only=grid_only)
        if s_n <= cert.q_joint + 1e-12:
            covered += 1
    n = len(scenes)
    return {
        "n": n,
        "covered_count": covered,
        "covered_rate": float(covered) / float(n) if n > 0 else 0.0,
        "target_rate": 1.0 - cert.delta_H,
        "q_joint": float(cert.q_joint),
    }
