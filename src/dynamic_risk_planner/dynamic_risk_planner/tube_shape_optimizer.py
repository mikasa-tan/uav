"""Fixed-budget dual-guided tube width optimizer (Proposal A §4.2 & §4.5).

Computes positive relative widths b_{i,s} = c_{i,s} * exp(v_{i,s}) with:
  sum_{(i,s) in I(X)} v_{i,s} = 0,   -log_scale_max <= v_{i,s} <= log_scale_max

Strictly reads SceneContext (X) and PredictionResult only; NEVER reads FutureTruth (Y).
"""

import math
import time
from typing import Dict, List, Optional, Tuple
import numpy as np

from .types import PredictionResult, SceneContext, SpanKey, TubeShape
from .spline_utils import all_span_supports
from .tube_generator import compute_separating_normals
from .safety_refiner import SafetyRefiner


def project_log_shape(z: np.ndarray, log_scale_max: float, tol: float = 1e-12, max_bisect: int = 100) -> np.ndarray:
    """Exact projection onto V = {v : sum(v) = 0, -u_max <= v <= u_max} via scalar bisection.

    Solves sum_k clip(z_k - tau, -u_max, u_max) = 0 for tau (Proposal §4.5).
    Edge cases:
      m == 0 -> empty array
      m == 1 -> [0.0]
    """
    arr = np.asarray(z, dtype=float)
    m = len(arr)
    if m == 0:
        return arr.copy()
    if m == 1:
        return np.zeros(1, dtype=float)
    u_max = float(log_scale_max)
    if u_max <= 0.0:
        return np.zeros(m, dtype=float)

    lo = float(np.min(arr) - u_max - 1.0)
    hi = float(np.max(arr) + u_max + 1.0)
    for _ in range(max_bisect):
        mid = 0.5 * (lo + hi)
        s = float(np.sum(np.clip(arr - mid, -u_max, u_max)))
        if abs(s) <= tol:
            return np.clip(arr - mid, -u_max, u_max)
        if s > 0.0:
            lo = mid
        else:
            hi = mid
    mid = 0.5 * (lo + hi)
    return np.clip(arr - mid, -u_max, u_max)


class DualTubeShapeOptimizer:
    """Frozen fixed-budget dual-guided rule f_theta(X) -> TubeShape."""

    def __init__(
        self,
        refiner: SafetyRefiner,
        iterations: int = 2,
        step: float = 0.25,
        log_scale_max: float = 0.50,
        q_tilde: float = 1.0,
        grad_mode: str = "clip10",
        init_shape_fn=None,
        anchor_weight: float = 0.0,
    ) -> None:
        if grad_mode not in ("clip10", "raw", "maxnorm", "hard_only"):
            raise ValueError("grad_mode must be clip10/raw/maxnorm/hard_only")
        if not 0 <= anchor_weight <= 1 or (anchor_weight and init_shape_fn is None):
            raise ValueError("anchor requires an offline shape and weight in [0,1]")
        self.anchor_weight = anchor_weight
        self.grad_mode = grad_mode
        # Optional frozen offline log-shape used as v^0 (Ours-warm variant); None => v^0 = 0.
        self.init_shape_fn = init_shape_fn
        if iterations < 0:
            raise ValueError("iterations must be >= 0")
        if step < 0:
            raise ValueError("step must be >= 0")
        if log_scale_max < 0:
            raise ValueError("log_scale_max must be >= 0")
        if q_tilde <= 0:
            raise ValueError("q_tilde must be > 0")
        self.refiner = refiner
        self.iterations = int(iterations)
        self.step = float(step)
        self.log_scale_max = float(log_scale_max)
        self.q_tilde = float(q_tilde)

    def compute_shape(
        self,
        scene: SceneContext,
        prediction: PredictionResult,
        method_name: str = "Ours",
    ) -> Tuple[TubeShape, Dict[SpanKey, np.ndarray]]:
        """Run frozen dual-guided iterations and return (TubeShape, last_normals).

        If Q0 is invalid, proxy recovery fails, or numerical anomaly occurs,
        deterministically falls back to base widths b = c (Proposal §4.5 & A2).
        """
        t_begin = time.perf_counter()
        keys = prediction.all_keys
        c = dict(prediction.base_scales)
        m = len(keys)

        # Empty or invalid Q0 -> deterministic base fallback
        if m == 0 or not scene.q0_valid or self.iterations == 0:
            v = {k: 0.0 for k in keys}
            b = dict(c)
            reason = "" if m == 0 else ("q0_invalid" if not scene.q0_valid else "")
            return (
                TubeShape(
                    method=method_name,
                    all_keys=keys,
                    c=c,
                    v=v,
                    b=b,
                    iterations_used=0,
                    fallback_to_base=(not scene.q0_valid),
                    fallback_reason=reason,
                    solve_ms=(time.perf_counter() - t_begin) * 1000.0,
                ),
                {},
            )

        knots = np.asarray(scene.knots, dtype=float)
        supports = all_span_supports(knots, scene.degree)
        obs_map = {o.obstacle_id: o for o in scene.obstacles}
        ctrl_ref = np.asarray(scene.q0, dtype=float)
        normals = compute_separating_normals(ctrl_ref, supports, prediction, obs_map)

        # Single-pair exact degeneration: v = 0, b = c
        if m == 1:
            v = {keys[0]: 0.0}
            b = {keys[0]: c[keys[0]]}
            return (
                TubeShape(
                    method=method_name,
                    all_keys=keys,
                    c=c,
                    v=v,
                    b=b,
                    iterations_used=0,
                    solve_ms=(time.perf_counter() - t_begin) * 1000.0,
                ),
                normals,
            )

        v_vec = np.zeros(m, dtype=float)
        if self.init_shape_fn is not None:
            v_vec = project_log_shape(np.asarray(self.init_shape_fn(scene, prediction), dtype=float), self.log_scale_max)
        anchor = v_vec.copy()
        c_vec = np.asarray([c[k] for k in keys], dtype=float)
        b_vec = c_vec * np.exp(v_vec)

        recovery_triggered = False
        max_sat_ratio = 0.0
        qp_count = 0
        total_iters = 0
        last_lambda = {k: 0.0 for k in keys}
        last_grads = {k: 0.0 for k in keys}

        for it in range(self.iterations):
            radii = {k: float(self.q_tilde * b_vec[idx]) for idx, k in enumerate(keys)}
            out = self.refiner.solve_qp(
                scene=scene,
                prediction=prediction,
                radii=radii,
                normals=normals,
                ctrl_ref=ctrl_ref,
                allow_recovery=True,
            )
            qp_count += 1 + int(out.recovery_used)
            total_iters += out.osqp_iters
            if out.recovery_used:
                recovery_triggered = True
                max_sat_ratio = max(max_sat_ratio, out.slack_saturation_ratio)

            if not out.success or out.ctrl is None:
                # Frozen failure branch: output base widths b = c
                return (
                    TubeShape(
                        method=method_name,
                        all_keys=keys,
                        c=c,
                        v={k: 0.0 for k in keys},
                        b=dict(c),
                        iterations_used=it + 1,
                        recovery_triggered=recovery_triggered,
                        slack_saturation_ratio=max_sat_ratio,
                        fallback_to_base=True,
                        fallback_reason=out.status,
                        qp_count=qp_count,
                        total_osqp_iters=total_iters,
                        solve_ms=(time.perf_counter() - t_begin) * 1000.0,
                    ),
                    normals,
                )

            lam_vec = np.asarray([out.lambda_sums[k] for k in keys], dtype=float)
            if not np.all(np.isfinite(lam_vec)):
                return (
                    TubeShape(
                        method=method_name,
                        all_keys=keys,
                        c=c,
                        v={k: 0.0 for k in keys},
                        b=dict(c),
                        iterations_used=it + 1,
                        recovery_triggered=recovery_triggered,
                        slack_saturation_ratio=max_sat_ratio,
                        fallback_to_base=True,
                        fallback_reason="nonfinite_duals",
                        qp_count=qp_count,
                        total_osqp_iters=total_iters,
                        solve_ms=(time.perf_counter() - t_begin) * 1000.0,
                    ),
                    normals,
                )

            # Sensitivity wrt log-shape v_{i,s}: h_{i,s} = q_tilde * b_{i,s} * sum_j lambda_{i,s,j}
            h_vec = self.q_tilde * b_vec * lam_vec
            last_lambda = {k: float(lam_vec[idx]) for idx, k in enumerate(keys)}
            last_grads = {k: float(h_vec[idx]) for idx, k in enumerate(keys)}

            # Gradient descent step + exact zero-sum bounded projection
            # Scale step softly if huge recovery multipliers appear to prevent numerical blowup
            grad_norm = float(np.max(np.abs(h_vec))) if m > 0 else 0.0
            if self.grad_mode == "raw":
                eff_grad = h_vec
            elif self.grad_mode == "hard_only" and out.recovery_used:
                # Retain the recovered reference for normals only.
                eff_grad = np.zeros_like(h_vec)
            elif self.grad_mode in ("maxnorm", "hard_only"):
                # Scale magnitude only. Saturated rows can still dominate maxnorm.
                eff_grad = h_vec / grad_norm if grad_norm > 1e-12 else h_vec
            else:
                eff_grad = h_vec if grad_norm <= 10.0 else (h_vec * (10.0 / grad_norm))
            trial = v_vec - self.step * eff_grad
            # Proximal pull towards a frozen dev-trained, compensated-score anchor.
            if self.anchor_weight:
                trial += self.anchor_weight * (anchor - trial)
            v_vec = project_log_shape(trial, self.log_scale_max)
            b_vec = c_vec * np.exp(v_vec)

            # Update reference normals from proxy solution for next iteration
            ctrl_ref = out.ctrl
            normals = compute_separating_normals(ctrl_ref, supports, prediction, obs_map, prev_normals=normals)

        v_dict = {k: float(v_vec[idx]) for idx, k in enumerate(keys)}
        b_dict = {k: float(max(b_vec[idx], 1e-9)) for idx, k in enumerate(keys)}
        return (
            TubeShape(
                method=method_name,
                all_keys=keys,
                c=c,
                v=v_dict,
                b=b_dict,
                iterations_used=self.iterations,
                recovery_triggered=recovery_triggered,
                slack_saturation_ratio=max_sat_ratio,
                fallback_to_base=False,
                fallback_reason="",
                lambda_sums=last_lambda,
                grads=last_grads,
                qp_count=qp_count,
                total_osqp_iters=total_iters,
                solve_ms=(time.perf_counter() - t_begin) * 1000.0,
            ),
            normals,
        )
