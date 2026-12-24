"""Exogenous dynamic obstacle scenario generator (S0, S1, S2, S3, S4, S6).

Strictly generates independent episodes with separated immutable SceneContext (X)
and FutureTruth (Y).
"""

from typing import Dict, List, Tuple
import numpy as np

from .types import FutureTruth, ObstacleHistory, SceneContext, StaticBox
from .spline_utils import fit_nominal_q0, uniform_clamped_knots


def _make_history(
    obstacle_id: int,
    p_true_exec: np.ndarray,
    v_true_exec: np.ndarray,
    accel_bound: float,
    radius: float,
    rng: np.random.Generator,
    obs_noise_pos: float = 0.015,
    obs_noise_vel: float = 0.03,
) -> ObstacleHistory:
    obs_times = (-0.4, -0.3, -0.2, -0.1, 0.0)
    obs_pos = []
    obs_vel = []
    for t in obs_times:
        p = p_true_exec + t * v_true_exec + rng.normal(0.0, obs_noise_pos, size=3)
        p[2] = p_true_exec[2]
        v = v_true_exec + rng.normal(0.0, obs_noise_vel, size=3)
        v[2] = 0.0
        obs_pos.append(tuple(float(x) for x in p))
        obs_vel.append(tuple(float(x) for x in v))
    speed_bound = float(np.linalg.norm(v_true_exec) + accel_bound * 3.0 + 0.5)
    return ObstacleHistory(
        obstacle_id=obstacle_id,
        model_name="exogenous_obs_{}".format(obstacle_id),
        radius=float(radius),
        obs_times=obs_times,
        obs_positions=tuple(obs_pos),
        obs_velocities=tuple(obs_vel),
        speed_bound=speed_bound,
        accel_bound=float(accel_bound),
    )


def _simulate_exogenous_truth(
    obs_specs: List[dict],
    horizon: float,
    dt: float = 0.02,
) -> Tuple[np.ndarray, Dict[int, np.ndarray], Dict[int, Tuple[float, float]]]:
    """Generate exogenous future trajectories (CV + bounded sinusoidal/acceleration maneuver)."""
    n_steps = int(round(horizon / dt)) + 1
    times = np.linspace(0.0, horizon, n_steps)
    positions = {}  # type: Dict[int, np.ndarray]
    lipschitz = {}  # type: Dict[int, Tuple[float, float]]
    for spec in obs_specs:
        oid = spec["id"]
        p0 = spec["p0"]
        v0 = spec["v0"]
        a_vec = spec["accel"]
        maneuver_amp = spec["maneuver_amp"]
        omega = spec["omega"]
        # Perpendicular unit vector for smooth lateral weave
        vn = float(np.linalg.norm(v0[:2]))
        if vn > 1e-6:
            perp = np.array([-v0[1] / vn, v0[0] / vn, 0.0], dtype=float)
        else:
            perp = np.array([0.0, 1.0, 0.0], dtype=float)
        pts = (
            p0[None, :]
            + times[:, None] * v0[None, :]
            + 0.5 * (times[:, None] ** 2) * a_vec[None, :]
            + (maneuver_amp * (1.0 - np.cos(omega * times)))[:, None] * perp[None, :]
        )
        positions[oid] = pts
        # Conservative analytic Lipschitz bound on residual velocity ||o'(t) - o_hat'(t)||
        l_res = float(np.linalg.norm(a_vec) * horizon + maneuver_amp * omega + 0.35)
        lipschitz[oid] = (l_res, 0.0)
    return times, positions, lipschitz


def _generate_once(
    scene_id: str,
    episode_id: str,
    scenario_type: str,
    seed: int,
    split: str,
    horizon: float = 3.0,
    num_spans: int = 12,
    degree: int = 3,
    robot_radius: float = 0.40,
    tracking_error_bound: float = 0.03,
    geo_margin: float = 0.02,
    max_vel_axis: float = 1.0,
    max_acc_axis: float = 1.0,
    speed_scale: float = 1.0,
    radius_scale: float = 1.0,
    accel_scale: float = 1.0,
    tier: str = "base",
    corridor_scale: float = 1.0,
) -> Tuple[SceneContext, FutureTruth]:
    """Generate one independent (SceneContext, FutureTruth) pair."""
    rng = np.random.default_rng(seed)
    knots = uniform_clamped_knots(horizon, num_spans, degree)

    start_pos = np.array([0.0, 0.0, 1.0], dtype=float)
    start_vel = np.array([rng.uniform(0.35, 0.70), 0.0, 0.0], dtype=float)
    start_acc = np.array([0.0, 0.0, 0.0], dtype=float)
    goal_pos = np.array([2.2 + rng.uniform(-0.2, 0.4), rng.uniform(-0.2, 0.2), 1.0], dtype=float)
    static_boxes = ()  # type: Tuple[StaticBox, ...]
    obs_specs = []  # type: List[dict]

    if scenario_type == "S1":
        # Crossing: 1–3 targets crossing UAV path
        n_obs = int(rng.integers(1, 4))
        for i in range(n_obs):
            t_cross = float(rng.uniform(0.6, 2.2))
            x_cross = float(0.75 * goal_pos[0] * (t_cross / horizon) + rng.uniform(-0.15, 0.15))
            speed = float(rng.uniform(0.45, 1.15))
            side = 1.0 if rng.random() < 0.5 else -1.0
            v0 = np.array([rng.uniform(-0.15, 0.15), -side * speed, 0.0], dtype=float)
            p0 = np.array([x_cross - v0[0] * t_cross, side * speed * t_cross + rng.uniform(-0.2, 0.2), 1.0], dtype=float)
            accel_mag = float(rng.uniform(0.0, 0.22))
            accel = np.array([rng.uniform(-0.08, 0.08), accel_mag * rng.choice([-1.0, 1.0]), 0.0], dtype=float)
            obs_specs.append(dict(
                id=i + 1, p0=p0, v0=v0, accel=accel, t_ref=t_cross,
                maneuver_amp=float(rng.uniform(0.0, 0.12)),
                omega=float(rng.uniform(0.8, 1.8)),
                radius=float(rng.uniform(0.18, 0.26)),
                accel_bound=0.63,
            ))
    elif scenario_type == "S2":
        # Narrow corridor (width 2.0–2.8 m) with oncoming + crossing obstacles
        half_w = float(rng.uniform(1.15, 1.45)) * float(corridor_scale)
        static_boxes = (
            StaticBox("wall_left", (0.5, half_w, 0.0), (2.2, half_w + 0.4, 2.2)),
            StaticBox("wall_right", (0.5, -half_w - 0.4, 0.0), (2.2, -half_w, 2.2)),
        )
        # Primary conflicting obstacle inside corridor + 1–2 flank/distant ones
        speed = float(rng.uniform(0.40, 0.90))
        side = 1.0 if rng.random() < 0.5 else -1.0
        v0 = np.array([rng.uniform(-0.25, 0.05), -side * speed * 0.45, 0.0], dtype=float)
        p0 = np.array([rng.uniform(1.2, 2.0), side * rng.uniform(0.25, 0.70), 1.0], dtype=float)
        accel = np.array([rng.uniform(-0.10, 0.10), rng.uniform(-0.15, 0.15), 0.0], dtype=float)
        obs_specs.append(dict(
            id=1, p0=p0, v0=v0, accel=accel,
            maneuver_amp=float(rng.uniform(0.02, 0.10)),
            omega=float(rng.uniform(0.8, 1.5)),
            radius=0.20,
            accel_bound=0.41,
        ))
        for j in range(1 if corridor_scale > 1.0 else int(rng.integers(1, 3))):
            p_far = np.array([rng.uniform(0.8, 2.5), rng.choice([-1.0, 1.0]) * rng.uniform(0.7, 1.0), 1.0], dtype=float)
            v_far = np.array([rng.uniform(-0.35, 0.35), rng.uniform(-0.2, 0.2), 0.0], dtype=float)
            obs_specs.append(dict(
                id=2 + j, p0=p_far, v0=v_far,
                accel=np.array([rng.uniform(-0.08, 0.08), rng.uniform(-0.08, 0.08), 0.0], dtype=float),
                maneuver_amp=float(rng.uniform(0.0, 0.08)),
                omega=1.0,
                radius=0.18,
                accel_bound=0.20,
            ))
    elif scenario_type == "S3":
        # Dense dynamic: 5–8 obstacles (heterogeneous maneuvers, near & far)
        n_obs = int(rng.integers(5, 9))
        for i in range(n_obs):
            t_cross = 1.5
            if i < 2:
                # Near-field potentially conflicting obstacles
                t_cross = float(rng.uniform(0.7, 2.3))
                x_cross = float(0.4 + 1.5 * (t_cross / horizon) + rng.uniform(-0.2, 0.2))
                side = 1.0 if i % 2 == 0 else -1.0
                speed = float(rng.uniform(0.5, 1.0))
                v0 = np.array([rng.uniform(-0.2, 0.2), -side * speed, 0.0], dtype=float)
                p0 = np.array([x_cross - v0[0] * t_cross, side * speed * t_cross + rng.uniform(-0.15, 0.15), 1.0], dtype=float)
                accel_mag = float(rng.uniform(0.05, 0.25))
            else:
                # Mid/far-field obstacles to test m=|I(X)| log-sum scaling & q cancellation
                side = 1.0 if rng.random() < 0.5 else -1.0
                p0 = np.array([rng.uniform(0.0, 3.2), side * rng.uniform(1.3, 2.8), 1.0], dtype=float)
                v0 = np.array([rng.uniform(-0.6, 0.6), rng.uniform(-0.4, 0.4), 0.0], dtype=float)
                accel_mag = float(rng.uniform(0.0, 0.15))
            accel = np.array([rng.uniform(-0.1, 0.1), accel_mag * rng.choice([-1.0, 1.0]), 0.0], dtype=float)
            obs_specs.append(dict(
                id=i + 1, p0=p0, v0=v0, accel=accel, t_ref=t_cross,
                maneuver_amp=float(rng.uniform(0.0, 0.10)),
                omega=float(rng.uniform(0.8, 2.0)),
                radius=float(rng.uniform(0.16, 0.24)),
                accel_bound=0.67,
            ))
    elif scenario_type == "S6":
        # Staggered / 3D follow / over-flight diagnostic
        v0 = np.array([float(start_vel[0]) + rng.uniform(-0.1, 0.1), rng.uniform(-0.15, 0.15), 0.0], dtype=float)
        p0 = np.array([float(rng.uniform(0.95, 1.35)), rng.uniform(-0.25, 0.25), 1.0], dtype=float)
        accel = np.array([rng.uniform(-0.08, 0.08), rng.uniform(-0.08, 0.08), 0.0], dtype=float)
        obs_specs.append(dict(
            id=1, p0=p0, v0=v0, accel=accel,
            maneuver_amp=float(rng.uniform(0.0, 0.06)),
            omega=1.0,
            radius=0.20,
            accel_bound=0.18,
        ))
        # Second obstacle at different altitude or staggered behind
        obs_specs.append(dict(
            id=2,
            p0=np.array([rng.uniform(1.0, 2.0), rng.uniform(0.5, 1.1), rng.uniform(1.0, 1.7)], dtype=float),
            v0=np.array([rng.uniform(-0.2, 0.4), rng.uniform(-0.3, 0.1), 0.0], dtype=float),
            accel=np.zeros(3),
            maneuver_amp=0.04,
            omega=1.0,
            radius=0.20,
            accel_bound=0.15,
        ))
    elif scenario_type == "S4":
        # Distribution shift (faster + sharper maneuvers; outside strict guarantee)
        n_obs = int(rng.integers(2, 5))
        for i in range(n_obs):
            t_cross = float(rng.uniform(0.5, 2.0))
            side = 1.0 if i % 2 == 0 else -1.0
            speed = float(rng.uniform(1.2, 2.0))
            v0 = np.array([rng.uniform(-0.2, 0.2), -side * speed, 0.0], dtype=float)
            p0 = np.array([1.1 - v0[0] * t_cross, side * speed * t_cross, 1.0], dtype=float)
            accel = np.array([rng.uniform(-0.25, 0.25), rng.uniform(-0.45, 0.45), 0.0], dtype=float)
            obs_specs.append(dict(
                id=i + 1, p0=p0, v0=v0, accel=accel, t_ref=t_cross,
                maneuver_amp=float(rng.uniform(0.10, 0.25)),
                omega=float(rng.uniform(1.5, 2.5)),
                radius=0.22,
                accel_bound=2.10,
            ))
    else:
        raise ValueError("Unsupported scenario_type: {}".format(scenario_type))

    # Public class bounds above cover max ||a|| + max amplitude * max omega**2.
    # Never expose a realized future acceleration through predictor metadata.
    # Difficulty tiering (development-only): rescale speed about each obstacle's reference time so the
    # crossing geometry is preserved, then rescale size and maneuver intensity.
    for spec in obs_specs:
        t_ref = float(spec.get("t_ref", 1.5))
        v_new = spec["v0"] * speed_scale
        spec["p0"] = spec["p0"] + (spec["v0"] - v_new) * t_ref
        spec["v0"] = v_new
        spec["accel"] = spec["accel"] * accel_scale
        spec["maneuver_amp"] = spec["maneuver_amp"] * accel_scale
        spec["accel_bound"] = spec["accel_bound"] * max(accel_scale, 0.3)
        spec["radius"] = spec["radius"] * radius_scale

    q0 = fit_nominal_q0(start_pos, start_vel, start_acc, goal_pos, knots, degree)
    histories = tuple(
        _make_history(s["id"], s["p0"], s["v0"], s["accel_bound"], s["radius"], rng)
        for s in obs_specs
    )
    t_grid, true_pos_dict, lipschitz = _simulate_exogenous_truth(obs_specs, horizon, dt=0.02)

    # Account for the actual estimation error even on rare Gaussian noise tails.
    for obs, spec in zip(histories, obs_specs):
        dv = np.linalg.norm(np.mean(obs.obs_velocities, axis=0) - spec["v0"])
        L, eps = lipschitz[obs.obstacle_id]
        lipschitz[obs.obstacle_id] = (float(L + max(0.0, dv - 0.35)), eps)

    scene = SceneContext(
        scene_id=scene_id,
        episode_id=episode_id,
        scenario_type=scenario_type,
        seed=seed,
        split=split,
        t_obs=10.0,
        t_exec=10.0,
        horizon=horizon,
        knots=tuple(float(x) for x in knots),
        degree=degree,
        q0=tuple(tuple(float(c) for c in row) for row in q0),
        start_pos=tuple(float(x) for x in start_pos),
        start_vel=tuple(float(x) for x in start_vel),
        start_acc=tuple(float(x) for x in start_acc),
        goal_pos=tuple(float(x) for x in goal_pos),
        static_boxes=static_boxes,
        obstacles=histories,
        robot_radius=robot_radius,
        tracking_error_bound=tracking_error_bound,
        geo_margin=geo_margin,
        max_vel_axis=max_vel_axis,
        max_acc_axis=max_acc_axis,
    )
    truth = FutureTruth(
        scene_id=scene_id,
        times=tuple(float(t) for t in t_grid),
        positions={
            oid: tuple(tuple(float(c) for c in row) for row in arr)
            for oid, arr in true_pos_dict.items()
        },
        lipschitz_bounds=lipschitz,
        analytic_exact=True,
    )
    return scene, truth


def start_clearance(scene: SceneContext) -> float:
    """Causal (X-only) initial clearance after all fixed physical inflation, minimum over obstacles."""
    need = scene.robot_radius + scene.tracking_error_bound + scene.geo_margin
    start = np.asarray(scene.start_pos, dtype=float)
    vals = [float(np.linalg.norm(start - np.asarray(o.obs_positions[-1])) - o.radius - need) for o in scene.obstacles]
    return min(vals) if vals else float("inf")


def generate_scene(*args, min_start_clearance=None, max_tries: int = 200, **kwargs):
    """Generate one independent (X, Y) pair; optionally resample until the X-only initial clearance
    leaves room for a calibrated tube. The rule uses only X and is applied identically to all splits.
    """
    seed = kwargs.get("seed", args[3] if len(args) > 3 else 0)
    if min_start_clearance is None:
        return _generate_once(*args, **kwargs)
    for attempt in range(max_tries):
        kw = dict(kwargs)
        kw["seed"] = int(seed) + attempt * 1000003
        if len(args) > 3:
            raise ValueError("pass seed as keyword when using min_start_clearance")
        sc, tr = _generate_once(*args, **kw)
        if start_clearance(sc) >= min_start_clearance:
            return sc, tr
    raise RuntimeError("no scene satisfying min_start_clearance={}".format(min_start_clearance))
