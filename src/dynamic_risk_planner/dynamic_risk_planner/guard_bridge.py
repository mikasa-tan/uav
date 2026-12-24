"""Bridge to tools/research_guard.py (read-only reuse; NEVER touches research/state.json)."""

import hashlib
import os
import sys
from typing import Dict, List, Tuple

from .types import SceneContext, SpanKey

_REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
if _REPO_ROOT not in sys.path:
    sys.path.insert(0, _REPO_ROOT)

from tools import research_guard  # noqa: E402


def _sha256_str(text: str) -> str:
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


def span_key_to_str(key: SpanKey) -> str:
    return "obs{}:span{}".format(key[0], key[1])


def build_synthetic_rule_package(
    method: str,
    delta_H: float,
    time_grid: List[float],
    effective_config_bytes: bytes,
    implementation_bytes: bytes,
    git_sha: str = "bfda51284c8c1b476043255a8145ef925a3778a5",
    version: str = "proposal-a-dev-0.1",
) -> Tuple[dict, Dict[str, bytes], str]:
    """Construct a complete rule dict matching all 25 RULE_FIELDS in research_guard.py."""
    if method not in ("Ours", "B2M", "B6"):
        raise ValueError("research_guard preview supports methods Ours/B2M/B6, got {}".format(method))
    rule = {
        "method": method,
        "kind": "SYNTHETIC",
        "complete": True,
        "version": version,
        "predictor": "FrozenCVPredictor_v1",
        "predictor_params": "causal_window_0.4s_floor_0.05",
        "base_scale": "linear_t1_plus_accel_t1sq",
        "scale_floor": "0.05m",
        "Q0": "quintic_hermite_c2_exact_start",
        "knots": "uniform_12_spans_degree_3",
        "time_parameterization": "fixed_horizon_3.0s_locked_before_width",
        "width_rule": "{}_frozen_log_shape_v1".format(method),
        "proxy_qp": "osqp_swept_halfspace_l2_smooth_goal_ref",
        "iterations": "fixed_L2_proxy_updates",
        "step": "eta_0.25_grad_clip_10",
        "projection": "exact_bisection_zero_sum_box_0.5",
        "normals": "centroid_diff_unit_with_perp_fallback",
        "recovery": "dynamic_slack_kappa_200_fallback_base",
        "tolerances": "osqp_1e-5_verify_1e-4",
        "budget": "90ms_online_deadline_per_attempt",
        "randomness": "deterministic_zero_randomness",
        "failure_output": "fallback_base_scale_c_retain_scene",
        "objects": "all_modeled_obstacles_all_nondegenerate_spans",
        "compensation": "max_grid_plus_Lres_ds_plus_eps_gt",
        "scoring": "scene_max_upper_over_b_empty_zero",
        "measurement": "synthetic_exogenous_truth_dt_0.02s",
        "sampling": "single_preselected_horizon_v1",
        "scope": "exogenous_single_horizon_dev_only",
        "dependencies": {"osqp": "1.0.4", "numpy": "1.17.4", "scipy": "1.3.3"},
        "git": git_sha,
        "time_grid": [float(t) for t in time_grid],
        "delta_H": float(delta_H),
    }
    files = {
        "implementation": implementation_bytes,
        "effective_config": effective_config_bytes,
    }
    frozen_sha = research_guard.rule_hash(rule, files)
    return rule, files, frozen_sha


def build_synthetic_manifest(
    dev_scenes: List[SceneContext],
    cert_scenes: List[SceneContext],
    val_scenes: List[SceneContext],
    all_keys_by_scene: Dict[str, Tuple[SpanKey, ...]],
    version: str = "proposal-a-synth-dev-1",
) -> Tuple[dict, str]:
    """Build a synthetic 3-split manifest passing research_guard.check_manifest()."""
    episodes = []

    def _row(scene: SceneContext, role: str, idx: int) -> dict:
        keys = all_keys_by_scene.get(scene.scene_id, ())
        span_strs = [span_key_to_str(k) for k in keys]
        cfg_sha = _sha256_str("cfg:{}:{}".format(role, scene.scene_id))
        cnt_sha = _sha256_str("cnt:{}:{}".format(role, scene.scene_id))
        fut_sha = _sha256_str("fut:{}:{}:{}".format(role, scene.scene_id, scene.seed))
        base = {
            "dataset_role": role,
            "episode_id": scene.episode_id,
            "scene_id": scene.scene_id,
            "map_source": "{}_{}_{}".format(role, scene.map_source, scene.scene_id),
            "template_source": "{}_{}_{}".format(role, scene.template_source, scene.scene_id),
            "motion_source": "{}_{}_{}".format(role, scene.motion_source, scene.scene_id),
            "generator": "proposal_a_scenario_gen",
            "generator_version": "1.0",
            "seed_namespace": "proposal_a_{}".format(role),
            "seed": int(scene.seed),
            "config_sha256": cfg_sha,
            "content_sha256": cnt_sha,
            "future_sha256": [fut_sha],
            "fragment_status": "VERIFIED",
            "usage_evidence": "synthetic_dev_only_{}_{}".format(role, idx),
        }
        if role == "D_alloc":
            base.update({
                "classification": "DEVELOPMENT_ONLY",
                "used_for_development": True,
                "history": "development",
            })
        else:
            base.update({
                "classification": "CANDIDATE",
                "used_for_development": False,
                "history": "unused",
                "independence_evidence": "disjoint_seed_and_provenance_{}".format(scene.seed),
                "sampling": "single_preselected_horizon_v1",
                "preselected": True,
                "complete_horizon": True,
                "window_count": 1,
                "object_spans": span_strs,
            })
        return base

    for i, s in enumerate(dev_scenes):
        episodes.append(_row(s, "D_alloc", i))
    for i, s in enumerate(cert_scenes):
        episodes.append(_row(s, "D_cert", i))
    for i, s in enumerate(val_scenes):
        episodes.append(_row(s, "D_test", i))

    manifest = {"version": version, "synthetic": True, "episodes": episodes}
    pinned = research_guard.digest(manifest)
    research_guard.check_manifest(manifest, pinned)
    return manifest, pinned


def issue_and_verify_preview(
    rule: dict,
    files: Dict[str, bytes],
    manifest: dict,
    pinned_manifest_sha: str,
    replay_scenes: Dict[str, Dict[SpanKey, Dict[str, float]]],
) -> dict:
    """Issue a synthetic DEVELOPMENT_ONLY certificate via research_guard.preview() and verify it."""
    frozen_sha = research_guard.rule_hash(rule, files)
    replay_payload = {
        "method": rule["method"],
        "rule_sha256": frozen_sha,
        "manifest_sha256": pinned_manifest_sha,
        "scenes": {
            sid: {span_key_to_str(k): v for k, v in span_dict.items()}
            for sid, span_dict in replay_scenes.items()
        },
    }
    cert = research_guard.preview(rule, files, manifest, pinned_manifest_sha, replay_payload)
    if cert["status"] == "FINITE":
        research_guard.verify_preview(cert, rule, files, manifest, pinned_manifest_sha, replay_payload)
    return cert
