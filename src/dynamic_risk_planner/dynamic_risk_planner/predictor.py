"""Frozen CV predictor and positive base scale c_{i,s}(X) > 0 (Proposal §4.2)."""

from typing import Dict, List, Tuple
import numpy as np

from .types import ObstacleHistory, PredictionResult, SceneContext, SpanKey
from .spline_utils import nondegenerate_spans


class FrozenCVPredictor:
    """Deterministic causal CV predictor with fixed positive base scale rule.

    Only reads SceneContext (X). Never accesses FutureTruth (Y).
    """

    def __init__(
        self,
        scale_floor: float = 0.05,
        sigma_pos: float = 0.03,
        sigma_vel: float = 0.08,
        accel_coeff: float = 0.04,
    ) -> None:
        if scale_floor <= 0:
            raise ValueError("scale_floor must be strictly positive")
        self.scale_floor = float(scale_floor)
        self.sigma_pos = float(sigma_pos)
        self.sigma_vel = float(sigma_vel)
        self.accel_coeff = float(accel_coeff)

    def _estimate_cv(self, obs: ObstacleHistory) -> Tuple[np.ndarray, np.ndarray]:
        """Causal velocity & position estimate propagated to t_exec (t = 0)."""
        times = np.asarray(obs.obs_times, dtype=float)
        positions = np.asarray(obs.obs_positions, dtype=float)
        velocities = np.asarray(obs.obs_velocities, dtype=float)
        if len(times) == 0:
            raise ValueError("Empty obstacle history for id={}".format(obs.obstacle_id))
        vel = np.mean(velocities, axis=0)
        # Align each sample to t_exec = 0 before averaging
        aligned = positions + (0.0 - times)[:, None] * vel[None, :]
        pos_at_exec = np.mean(aligned, axis=0)
        return pos_at_exec, vel

    def predict(self, scene: SceneContext) -> PredictionResult:
        spans = nondegenerate_spans(np.asarray(scene.knots, dtype=float), scene.degree)
        span_times = tuple((t0, t1) for _, t0, t1 in spans)
        cv_state = {}  # type: Dict[int, Tuple[np.ndarray, np.ndarray]]
        base_scales = {}  # type: Dict[SpanKey, float]
        all_keys = []  # type: List[SpanKey]

        for obs in sorted(scene.obstacles, key=lambda o: o.obstacle_id):
            p0, v0 = self._estimate_cv(obs)
            cv_state[obs.obstacle_id] = (p0, v0)
            for s_idx, t0, t1 in spans:
                key = (obs.obstacle_id, s_idx)
                all_keys.append(key)
                # Base scale grows monotonically with span end time and obstacle maneuver bound
                c_val = (
                    self.scale_floor
                    + self.sigma_pos
                    + self.sigma_vel * t1
                    + self.accel_coeff * obs.accel_bound * (t1 ** 2)
                )
                base_scales[key] = float(max(c_val, self.scale_floor))

        return PredictionResult(
            t_exec=scene.t_exec,
            cv_state=cv_state,
            base_scales=base_scales,
            all_keys=tuple(all_keys),
            span_times=span_times,
        )

    @staticmethod
    def eval_center(cv_state: Dict[int, Tuple[np.ndarray, np.ndarray]], obs_id: int, t: float) -> np.ndarray:
        p0, v0 = cv_state[obs_id]
        return p0 + float(t) * v0
