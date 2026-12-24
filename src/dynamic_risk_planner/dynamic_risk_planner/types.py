"""Immutable data contracts for Proposal A (strict X / Y isolation)."""

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple
import numpy as np

# (obstacle_id, span_index)
SpanKey = Tuple[int, int]


@dataclass(frozen=True)
class StaticBox:
    """Axis-aligned static obstacle box in planning frame."""
    box_id: str
    lo: Tuple[float, float, float]
    hi: Tuple[float, float, float]


@dataclass(frozen=True)
class ObstacleHistory:
    """Causal obstacle observation history available at planning time t_obs."""
    obstacle_id: int
    model_name: str
    radius: float  # enclosing sphere radius r_{obs,i} (m)
    obs_times: Tuple[float, ...]  # relative to t_exec (<= 0)
    obs_positions: Tuple[Tuple[float, float, float], ...]
    obs_velocities: Tuple[Tuple[float, float, float], ...]
    speed_bound: float = 2.0  # conservative upper bound for residual Lipschitz L_res
    accel_bound: float = 0.5


@dataclass(frozen=True)
class SceneContext:
    """X: information strictly available at planning time. Contains NO future truth Y."""
    scene_id: str
    episode_id: str
    scenario_type: str  # S0, S1, S2, S3, S4, S6
    seed: int
    split: str  # dev, q_dev, val, D_alloc, D_cert, D_test
    t_obs: float
    t_exec: float
    horizon: float
    knots: Tuple[float, ...]
    degree: int
    q0: Tuple[Tuple[float, float, float], ...]  # nominal initial control points Q^0
    start_pos: Tuple[float, float, float]
    start_vel: Tuple[float, float, float]
    start_acc: Tuple[float, float, float]
    goal_pos: Tuple[float, float, float]
    static_boxes: Tuple[StaticBox, ...]
    obstacles: Tuple[ObstacleHistory, ...]
    # Deterministic execution bounds (Proposal §5.1 A4)
    robot_radius: float = 0.40
    tracking_error_bound: float = 0.03
    geo_margin: float = 0.02
    max_vel_axis: float = 1.0
    max_acc_axis: float = 1.0
    max_obs_age: float = 0.25
    deadline_s: float = 0.09
    q0_valid: bool = True
    # Provenance for research_guard compatibility
    map_source: str = "synthetic_map"
    template_source: str = "synthetic_template"
    motion_source: str = "exogenous_script"
    sampling_tag: str = "single_preselected_horizon_v1"

    def __post_init__(self) -> None:
        if self.horizon <= 0:
            raise ValueError("horizon must be positive")
        if self.degree < 1:
            raise ValueError("degree must be >= 1")


@dataclass(frozen=True)
class FutureTruth:
    """Y: ground-truth obstacle motion on [t_exec, t_exec + T]. Used ONLY for scoring."""
    scene_id: str
    # Exact continuous piecewise evaluation via sampled dense grid (or analytic callbacks)
    times: Tuple[float, ...]  # relative to t_exec in [0, T], endpoints included
    # obstacle_id -> tuple of (x, y, z) aligned with `times`
    positions: Dict[int, Tuple[Tuple[float, float, float], ...]]
    # obstacle_id -> (L_res upper bound m/s, eps_gt m)
    lipschitz_bounds: Dict[int, Tuple[float, float]] = field(default_factory=dict)
    analytic_exact: bool = True


@dataclass(frozen=True)
class PredictionResult:
    """Output of frozen predictor and positive base scale c_{i,s}(X)."""
    t_exec: float
    # obstacle_id -> (num_spans, 2) or callable parameters: start/end center on span
    # For CV prediction: obs_id -> (p_at_exec (3,), v_est (3,))
    cv_state: Dict[int, Tuple[np.ndarray, np.ndarray]]
    # Positive base scale c_{i,s}(X) > 0 for every (i, s) in I(X)
    base_scales: Dict[SpanKey, float]
    all_keys: Tuple[SpanKey, ...]
    # Optional richer features per (i, s) for B3 / B6 / diagnostics
    span_times: Tuple[Tuple[float, float], ...]


@dataclass(frozen=True)
class TubeShape:
    """Output of frozen width generation rule f_theta(X)."""
    method: str
    all_keys: Tuple[SpanKey, ...]
    c: Dict[SpanKey, float]  # base scales (m)
    v: Dict[SpanKey, float]  # dimensionless log-shape adjustments
    b: Dict[SpanKey, float]  # positive relative widths b = c * exp(v) (m)
    iterations_used: int = 0
    recovery_triggered: bool = False
    slack_saturation_ratio: float = 0.0
    fallback_to_base: bool = False
    fallback_reason: str = ""
    lambda_sums: Dict[SpanKey, float] = field(default_factory=dict)
    grads: Dict[SpanKey, float] = field(default_factory=dict)
    qp_count: int = 0
    total_osqp_iters: int = 0
    solve_ms: float = 0.0


@dataclass(frozen=True)
class CalibratedTube:
    """Locked final radii rho_{i,s} = q_joint * b_{i,s} used in hard refinement."""
    method: str
    q_joint: float
    delta_H: float
    rule_sha256: str
    b: Dict[SpanKey, float]
    rho: Dict[SpanKey, float]
    all_keys: Tuple[SpanKey, ...]


@dataclass(frozen=True)
class Certificate:
    """Joint conformal calibration certificate (DEVELOPMENT_ONLY in D_alloc)."""
    kind: str  # DEVELOPMENT_ONLY
    formal: bool
    method: str
    delta_H: float
    N: int
    k: int
    q_joint: Optional[float]  # None => NO_FINITE_TUBE (never truncated!)
    status: str  # FINITE or NO_FINITE_TUBE
    rule_sha256: str
    manifest_sha256: str
    scores_summary: Dict[str, float] = field(default_factory=dict)
    raw_dict: Optional[dict] = None


@dataclass(frozen=True)
class VerificationReport:
    """Output of continuous_verifier.py covering Proposal §5.1 A4."""
    accepted: bool
    reason: str
    dynamic_ok: bool
    static_ok: bool
    dynamics_ok: bool
    initial_c2_ok: bool
    timing_ok: bool
    cert_ok: bool
    max_vel_axis: float
    max_acc_axis: float
    min_dynamic_margin: float
    checked_pairs: int
    failed_keys: Tuple[SpanKey, ...] = ()
    verify_ms: float = 0.0


@dataclass(frozen=True)
class RefinementResult:
    """Complete result for one planning attempt (all attempts retained in denominator)."""
    scene_id: str
    method: str
    accepted: bool
    timely: bool
    status: str  # ACCEPTED, REJECTED_INFEASIBLE, REJECTED_TIMEOUT, REJECTED_VERIFY, NO_FINITE_TUBE, Q0_FAILED
    reason: str
    control_points: Optional[np.ndarray]
    tube_shape: TubeShape
    calibrated_tube: Optional[CalibratedTube]
    verification: Optional[VerificationReport]
    qp_count: int
    normal_updates: int
    total_osqp_iters: int
    active_pair_count: int
    total_pair_count: int
    proxy_ms: float
    final_qp_ms: float
    verify_ms: float
    total_ms: float
    objective_value: float = float("inf")
