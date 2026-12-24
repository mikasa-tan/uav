"""Geometry bottleneck diagnostic (Proposal A §10.2 & G3).

Compares swept-support separation (Scheme A) against synchronous relative distance
(Scheme B diagnostic) on the analytic counterexample and the 200 val scenes.
"""

import json
import os
import pickle
import sys
import numpy as np

_PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if _PKG_ROOT not in sys.path:
    sys.path.insert(0, _PKG_ROOT)

from dynamic_risk_planner.predictor import FrozenCVPredictor  # noqa: E402
from dynamic_risk_planner.spline_utils import all_span_supports, uniform_clamped_knots  # noqa: E402
from dynamic_risk_planner.tube_generator import (  # noqa: E402
    compute_separating_normals,
    span_swept_separation_margin,
    sync_relative_distance_min,
    total_inflation_margin,
)


def run_diagnostic(out_dir: str) -> dict:
    # 1. Analytic §10.2 counterexample
    knots = uniform_clamped_knots(horizon=1.0, num_spans=1, degree=3)
    greville = np.array([(knots[i + 1] + knots[i + 2] + knots[i + 3]) / 3.0 for i in range(len(knots) - 4)])
    ctrl = np.zeros((len(greville), 3), dtype=float)
    ctrl[:, 0] = greville
    p0, v0 = np.array([0.4, 0.0, 0.0]), np.array([1.0, 0.0, 0.0])
    sync_min = sync_relative_distance_min(ctrl, knots, 3, p0, v0, 0.0, 1.0, samples=51)
    swept_pos = span_swept_separation_margin(ctrl, (0, 1, 2, 3), p0, v0, 0.0, 1.0, np.array([1.0, 0.0, 0.0]), 0.2)
    swept_neg = span_swept_separation_margin(ctrl, (0, 1, 2, 3), p0, v0, 0.0, 1.0, np.array([-1.0, 0.0, 0.0]), 0.2)

    # 2. Val-scene nominal Q0 swept vs sync false-rejection rate (zero prediction error)
    pkl_path = os.path.join(out_dir, "d_alloc_600.pkl")
    with open(pkl_path, "rb") as f:
        data = pickle.load(f)
    val_scenes, _ = data["val"]
    predictor = FrozenCVPredictor()

    total_spans = 0
    sync_safe_swept_reject = 0
    sync_unsafe = 0
    per_type = {}
    for sc in val_scenes:
        st = sc.scenario_type
        per_type.setdefault(st, {"spans": 0, "sync_safe_swept_reject": 0, "sync_unsafe": 0})
        pred = predictor.predict(sc)
        k_arr = np.asarray(sc.knots, dtype=float)
        supports = all_span_supports(k_arr, sc.degree)
        obs_map = {o.obstacle_id: o for o in sc.obstacles}
        q0 = np.asarray(sc.q0, dtype=float)
        normals = compute_separating_normals(q0, supports, pred, obs_map)
        for key in pred.all_keys:
            oid, s_idx = key
            (t0, t1), js = supports[s_idx]
            po, vo = pred.cv_state[oid]
            tot = total_inflation_margin(obs_map[oid], sc, 0.0)
            s_min = sync_relative_distance_min(q0, k_arr, sc.degree, po, vo, t0, t1, samples=21)
            sw_m = span_swept_separation_margin(q0, js, po, vo, t0, t1, normals[key], tot)
            total_spans += 1
            per_type[st]["spans"] += 1
            if s_min < tot:
                sync_unsafe += 1
                per_type[st]["sync_unsafe"] += 1
            elif sw_m < 0.0:
                sync_safe_swept_reject += 1
                per_type[st]["sync_safe_swept_reject"] += 1

    diag = {
        "analytic_counterexample": {
            "sync_min_distance_m": sync_min,
            "required_margin_m": 0.2,
            "swept_margin_plus_x": swept_pos,
            "swept_margin_minus_x": swept_neg,
            "false_rejection_confirmed": bool(sync_min > 0.2 and max(swept_pos, swept_neg) < 0.0),
        },
        "val_q0_zero_radius_diagnostic": {
            "total_obstacle_spans": total_spans,
            "sync_unsafe": sync_unsafe,
            "sync_safe_swept_reject": sync_safe_swept_reject,
            "false_rejection_rate": float(sync_safe_swept_reject) / float(max(total_spans, 1)),
            "per_scenario": {
                st: {
                    **vals,
                    "false_rejection_rate": float(vals["sync_safe_swept_reject"]) / float(max(vals["spans"], 1)),
                }
                for st, vals in per_type.items()
            },
        },
    }
    out_path = os.path.join(out_dir, "geometry_diagnostic.json")
    with open(out_path, "w") as f:
        json.dump(diag, f, indent=2)
    print("Saved geometry diagnostic -> {}".format(out_path))
    return diag


if __name__ == "__main__":
    repo_root = os.path.abspath(os.path.join(_PKG_ROOT, "..", ".."))
    run_diagnostic(os.path.join(repo_root, "artifacts", "proposal_a_dev_20261221"))
