"""All-attempt execution diagnostics and summary accounting (Proposal §6.3, §8.2, §10.2)."""

from collections import Counter
from typing import Dict, List
import numpy as np

from .types import RefinementResult


def summarize_results(results: List[RefinementResult]) -> Dict[str, object]:
    """Summarize all-attempt timely valid return rate and failure breakdown.

    Every attempt stays in the denominator (Q0 failures, infeasible, timeouts, rejections).
    """
    n = len(results)
    if n == 0:
        return {"count": 0, "timely_valid_rate": 0.0}

    timely_valid = [1 if (r.accepted and r.timely) else 0 for r in results]
    status_counts = dict(Counter(r.status for r in results))
    # Geometry-valid regardless of Python wall-clock deadline (separates feasibility from speed).
    valid_any = [1 if (r.control_points is not None and r.verification is not None
                       and r.verification.dynamic_ok and r.verification.static_ok
                       and r.verification.dynamics_ok and r.verification.initial_c2_ok
                       and r.verification.cert_ok) else 0 for r in results]
    total_ms = np.asarray([r.total_ms for r in results], dtype=float)
    proxy_ms = np.asarray([r.proxy_ms for r in results], dtype=float)
    final_ms = np.asarray([r.final_qp_ms for r in results], dtype=float)
    verify_ms = np.asarray([r.verify_ms for r in results], dtype=float)
    qp_counts = np.asarray([r.qp_count for r in results], dtype=float)
    osqp_iters = np.asarray([r.total_osqp_iters for r in results], dtype=float)
    recovery_rate = float(np.mean([1.0 if r.tube_shape.recovery_triggered else 0.0 for r in results]))
    fallback_rate = float(np.mean([1.0 if r.tube_shape.fallback_to_base else 0.0 for r in results]))

    return {
        "count": n,
        "timely_valid_count": int(sum(timely_valid)),
        "timely_valid_rate": float(np.mean(timely_valid)),
        "status_counts": status_counts,
        "valid_ignoring_deadline_rate": float(np.mean(valid_any)),
        "recovery_rate": recovery_rate,
        "fallback_to_base_rate": fallback_rate,
        "mean_qp_count": float(np.mean(qp_counts)),
        "mean_osqp_iters": float(np.mean(osqp_iters)),
        "total_ms_p50": float(np.percentile(total_ms, 50)),
        "total_ms_p95": float(np.percentile(total_ms, 95)),
        "total_ms_p99": float(np.percentile(total_ms, 99)),
        "proxy_ms_p50": float(np.percentile(proxy_ms, 50)),
        "final_qp_ms_p50": float(np.percentile(final_ms, 50)),
        "verify_ms_p50": float(np.percentile(verify_ms, 50)),
    }


def paired_difference_ci(
    a_results: List[RefinementResult],
    b_results: List[RefinementResult],
    n_boot: int = 2000,
    seed: int = 20260915,
    alpha: float = 0.05,
) -> Dict[str, float]:
    """Paired difference (A - B) in all-attempt timely valid return rate with bootstrap CI."""
    if len(a_results) != len(b_results) or len(a_results) == 0:
        raise ValueError("Paired results must have equal non-zero length")
    for ra, rb in zip(a_results, b_results):
        if ra.scene_id != rb.scene_id:
            raise ValueError("Scene ID mismatch: {} vs {}".format(ra.scene_id, rb.scene_id))
    ya = np.asarray([1.0 if (r.accepted and r.timely) else 0.0 for r in a_results], dtype=float)
    yb = np.asarray([1.0 if (r.accepted and r.timely) else 0.0 for r in b_results], dtype=float)
    diff = ya - yb
    mean_diff = float(np.mean(diff))
    rng = np.random.default_rng(seed)
    n = len(diff)
    boots = np.empty(n_boot, dtype=float)
    for i in range(n_boot):
        idx = rng.integers(0, n, size=n)
        boots[i] = float(np.mean(diff[idx]))
    lo = float(np.percentile(boots, 100.0 * alpha / 2.0))
    hi = float(np.percentile(boots, 100.0 * (1.0 - alpha / 2.0)))
    return {
        "n": int(n),
        "rate_a": float(np.mean(ya)),
        "rate_b": float(np.mean(yb)),
        "diff_mean": mean_diff,
        "ci_low": lo,
        "ci_high": hi,
        "a_only_wins": int(np.sum((ya == 1.0) & (yb == 0.0))),
        "b_only_wins": int(np.sum((ya == 0.0) & (yb == 1.0))),
    }
