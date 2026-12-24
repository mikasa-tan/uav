"""Run the full 600-scene D_alloc paired mechanism ablation (Ours vs B2M vs B6 + B1-B5).

Outputs JSON report, per-scene CSV summary, and research_guard preview certificate checks.
"""

import json
import os
import pickle
import sys
import time
from typing import Dict, List
import numpy as np

_PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if _PKG_ROOT not in sys.path:
    sys.path.insert(0, _PKG_ROOT)

from dynamic_risk_planner.baselines import (  # noqa: E402
    OfflineShapeB6,
    _base_shape,
    compute_b3_geometry_shape,
    compute_b4_feedback_shape,
    run_final_refinement,
)
from dynamic_risk_planner.continuous_verifier import evaluate_true_continuous_collision  # noqa: E402
from dynamic_risk_planner.execution_monitor import paired_difference_ci, summarize_results  # noqa: E402
from dynamic_risk_planner.guard_bridge import (  # noqa: E402
    build_synthetic_manifest,
    build_synthetic_rule_package,
    issue_and_verify_preview,
)
from dynamic_risk_planner.joint_calibrator import calibrate_method, evaluate_horizon_coverage  # noqa: E402
from dynamic_risk_planner.predictor import FrozenCVPredictor  # noqa: E402
from dynamic_risk_planner.safety_refiner import SafetyRefiner  # noqa: E402
from dynamic_risk_planner.tube_shape_optimizer import DualTubeShapeOptimizer  # noqa: E402


def run_ablation(out_dir: str, delta_H: float = 0.05, dual_iters: int = 2) -> dict:
    t_wall = time.perf_counter()
    pkl_path = os.path.join(out_dir, "d_alloc_600.pkl")
    with open(pkl_path, "rb") as f:
        data = pickle.load(f)

    dev_scenes, dev_truths = data["dev"]
    qdev_scenes, qdev_truths = data["q_dev"]
    val_scenes, val_truths = data["val"]

    predictor = FrozenCVPredictor(scale_floor=0.05, sigma_pos=0.03, sigma_vel=0.08, accel_coeff=0.04)
    refiner = SafetyRefiner(
        weight_smooth=1.0, weight_goal=2.0, weight_ref=0.5,
        recovery_kappa=200.0, eps_abs=1e-5, eps_rel=1e-5, max_iter=2000,
    )
    ours_opt = DualTubeShapeOptimizer(refiner, iterations=dual_iters, step=0.25, log_scale_max=0.50, q_tilde=1.0)

    # Fit B6 strictly on `dev` split only (never touches q_dev or val)
    print("[1/5] Fitting B6 offline shape weights on dev (200 scenes)...")
    b6 = OfflineShapeB6(log_scale_max=0.50)
    b6_weights = b6.fit(dev_scenes, dev_truths, predictor.predict, refiner)
    print("      B6 weights:", np.round(b6_weights, 4).tolist())

    # Build research_guard synthetic manifest covering all 600 scenes
    all_keys_map = {}
    for sc in dev_scenes + qdev_scenes + val_scenes:
        all_keys_map[sc.scene_id] = predictor.predict(sc).all_keys
    manifest, pinned_sha = build_synthetic_manifest(dev_scenes, qdev_scenes, val_scenes, all_keys_map)

    cfg_path = os.path.join(_PKG_ROOT, "config", "default_proposal_a.yaml")
    with open(cfg_path, "rb") as f:
        cfg_bytes = f.read()
    with open(os.path.join(_PKG_ROOT, "dynamic_risk_planner", "tube_shape_optimizer.py"), "rb") as f:
        impl_bytes = f.read()

    # Shape functions per method
    shape_fns = {
        "Ours": lambda sc, pr: ours_opt.compute_shape(sc, pr, "Ours")[0],
        "B2M": lambda sc, pr: _base_shape("B2M", pr),
        "B6": lambda sc, pr: b6.compute_shape(sc, pr),
        "B2": lambda sc, pr: _base_shape("B2", pr),
        "B1": lambda sc, pr: _base_shape("B1", pr),
        "B3": lambda sc, pr: compute_b3_geometry_shape(sc, pr, 0.50),
        "B4": lambda sc, pr: compute_b4_feedback_shape(sc, pr, refiner, 0.50, 2)[0],
    }

    print("[2/5] Calibrating independent q_joint per method on q_dev (200 scenes, delta_H={})...".format(delta_H))
    certs = {}
    guard_checks = {}
    sensitivity_grid = {}
    for m_name in ("Ours", "B2M", "B6", "B2", "B1", "B3", "B4"):
        is_grid = (m_name == "B1")
        rule_sha = "dev_{}_{}".format(m_name, pinned_sha[:16])
        guard_rule = guard_files = None
        if m_name in ("Ours", "B2M", "B6"):
            guard_rule, guard_files, rule_sha = build_synthetic_rule_package(
                method=m_name,
                delta_H=delta_H,
                time_grid=[0.0, 0.25, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0],
                effective_config_bytes=cfg_bytes,
                implementation_bytes=impl_bytes,
            )
        cert, scores, replay_scenes = calibrate_method(
            method=m_name,
            scenes=qdev_scenes,
            truths=qdev_truths,
            predict_fn=predictor.predict,
            shape_fn=shape_fns[m_name],
            delta_H=delta_H,
            rule_sha256=rule_sha,
            manifest_sha256=pinned_sha,
            grid_only=is_grid,
        )
        certs[m_name] = cert
        if m_name in ("Ours", "B2M", "B6"):
            gcert = issue_and_verify_preview(guard_rule, guard_files, manifest, pinned_sha, replay_scenes)
            guard_checks[m_name] = {"status": gcert["status"], "q_joint": gcert["q_joint"], "rule_sha256": gcert["rule_sha256"]}
            # Delta_H sensitivity grid (90%, 95%, 97%, 99%)
            from dynamic_risk_planner.joint_calibrator import conformal_order_statistic
            sensitivity_grid[m_name] = {}
            for dh in (0.10, 0.05, 0.03, 0.01):
                kk, qq, st = conformal_order_statistic(scores, dh)
                sensitivity_grid[m_name][str(dh)] = {"k": kk, "q_joint": qq, "status": st}
        print("      {:<4s}: status={} N={} k={} q_joint={:.4f}".format(
            m_name, cert.status, cert.N, cert.k, cert.q_joint if cert.q_joint is not None else float("inf")
        ))

    print("[3/5] Evaluating single-horizon joint coverage on held-out val (200 scenes)...")
    coverage = {}
    for m_name in ("Ours", "B2M", "B6", "B1", "B3", "B4"):
        cov = evaluate_horizon_coverage(
            val_scenes, val_truths, predictor.predict, shape_fns[m_name],
            certs[m_name], grid_only=(m_name == "B1"),
        )
        coverage[m_name] = cov
        print("      {:<4s}: empirical={:.3f} (target={:.2f})".format(m_name, cov["covered_rate"], cov["target_rate"]))

    print("[4/5] Running paired val evaluation (Ours, B2M, B6, B2, B3, B4, B5)...")
    results = {m: [] for m in ("Ours", "B2M", "B6", "B2", "B3", "B4", "B5")}
    true_collisions = {m: 0 for m in results}
    mean_final_rho = {m: [] for m in ("Ours", "B2M", "B6")}
    by_scenario = {s: {m: [] for m in ("Ours", "B2M", "B6")} for s in ("S1", "S2", "S3", "S6")}

    for sc in val_scenes:
        pred = predictor.predict(sc)
        tr = val_truths[sc.scene_id]
        t_arr = np.asarray(tr.times, dtype=float)
        p_dict = {oid: np.asarray(pts, dtype=float) for oid, pts in tr.positions.items()}

        # Ours
        ours_shape, ours_normals = ours_opt.compute_shape(sc, pred, "Ours")
        r_ours = run_final_refinement(
            sc, pred, ours_shape, certs["Ours"], refiner,
            init_normals=ours_normals, max_normal_updates=2,
            proxy_qp_count=ours_shape.qp_count,
            proxy_osqp_iters=ours_shape.total_osqp_iters,
            proxy_ms=ours_shape.solve_ms,
        )
        results["Ours"].append(r_ours)
        if r_ours.calibrated_tube:
            mean_final_rho["Ours"].append(float(np.mean(list(r_ours.calibrated_tube.rho.values()))))

        # B5 (reuses Ours' calibrated tube, discrete final QP)
        r_b5 = run_final_refinement(
            sc, pred, ours_shape, certs["Ours"], refiner,
            init_normals=ours_normals, max_normal_updates=0,
            proxy_qp_count=ours_shape.qp_count,
            proxy_osqp_iters=ours_shape.total_osqp_iters,
            proxy_ms=ours_shape.solve_ms,
            discrete_b5=True,
        )
        results["B5"].append(r_b5)

        # B2M (matched effort: same normal updates & proxy budget opportunity, fixed b=c)
        b2m_shape = _base_shape("B2M", pred)
        r_b2m = run_final_refinement(
            sc, pred, b2m_shape, certs["B2M"], refiner,
            init_normals=None, max_normal_updates=2 + dual_iters,
            proxy_qp_count=0, proxy_osqp_iters=0, proxy_ms=0.0,
        )
        results["B2M"].append(r_b2m)
        if r_b2m.calibrated_tube:
            mean_final_rho["B2M"].append(float(np.mean(list(r_b2m.calibrated_tube.rho.values()))))

        # B6 (offline learned shape)
        b6_shape = b6.compute_shape(sc, pred)
        r_b6 = run_final_refinement(
            sc, pred, b6_shape, certs["B6"], refiner,
            init_normals=None, max_normal_updates=2,
            proxy_qp_count=0, proxy_osqp_iters=0, proxy_ms=b6_shape.solve_ms,
        )
        results["B6"].append(r_b6)
        if r_b6.calibrated_tube:
            mean_final_rho["B6"].append(float(np.mean(list(r_b6.calibrated_tube.rho.values()))))

        # B2 (cheap fixed shape, 1 solve + 1 update)
        b2_shape = _base_shape("B2", pred)
        results["B2"].append(run_final_refinement(sc, pred, b2_shape, certs["B2"], refiner, max_normal_updates=1))

        # B3 (TTC/geometry heuristic)
        b3_shape = compute_b3_geometry_shape(sc, pred, 0.50)
        results["B3"].append(run_final_refinement(sc, pred, b3_shape, certs["B3"], refiner, max_normal_updates=2, proxy_ms=b3_shape.solve_ms))

        # B4 (constraint feedback)
        b4_shape, b4_normals = compute_b4_feedback_shape(sc, pred, refiner, 0.50, 2)
        results["B4"].append(run_final_refinement(
            sc, pred, b4_shape, certs["B4"], refiner,
            init_normals=b4_normals, max_normal_updates=2,
            proxy_qp_count=b4_shape.qp_count,
            proxy_osqp_iters=b4_shape.total_osqp_iters,
            proxy_ms=b4_shape.solve_ms,
        ))

        by_scenario[sc.scenario_type]["Ours"].append(r_ours)
        by_scenario[sc.scenario_type]["B2M"].append(r_b2m)
        by_scenario[sc.scenario_type]["B6"].append(r_b6)

        # True continuous collision check on accepted trajectories
        for m_name in results:
            r = results[m_name][-1]
            if r.accepted and r.control_points is not None:
                coll, _ = evaluate_true_continuous_collision(r.control_points, sc, t_arr, p_dict)
                if coll:
                    true_collisions[m_name] += 1

    print("[5/5] Computing paired effect intervals & saving report...")
    summaries = {m: summarize_results(res) for m, res in results.items()}
    pair_ours_b2m = paired_difference_ci(results["Ours"], results["B2M"])
    pair_ours_b6 = paired_difference_ci(results["Ours"], results["B6"])
    pair_ours_b2 = paired_difference_ci(results["Ours"], results["B2"])
    pair_ours_b3 = paired_difference_ci(results["Ours"], results["B3"])
    pair_ours_b4 = paired_difference_ci(results["Ours"], results["B4"])

    scenario_breakdown = {}
    for stype, mdict in by_scenario.items():
        scenario_breakdown[stype] = {
            "Ours_rate": float(np.mean([1.0 if (r.accepted and r.timely) else 0.0 for r in mdict["Ours"]])),
            "B2M_rate": float(np.mean([1.0 if (r.accepted and r.timely) else 0.0 for r in mdict["B2M"]])),
            "B6_rate": float(np.mean([1.0 if (r.accepted and r.timely) else 0.0 for r in mdict["B6"]])),
            "Ours_minus_B2M": paired_difference_ci(mdict["Ours"], mdict["B2M"]),
            "Ours_minus_B6": paired_difference_ci(mdict["Ours"], mdict["B6"]),
        }

    report = {
        "kind": "D_ALLOC_DEVELOPMENT_DIAGNOSTIC_ONLY",
        "formal_guarantee": False,
        "delta_H": delta_H,
        "dual_iterations": dual_iters,
        "horizon_s": 3.0,
        "max_vel_axis": 1.0,
        "max_acc_axis": 1.0,
        "log_scale_max": 0.50,
        "elapsed_wall_s": time.perf_counter() - t_wall,
        "b6_weights": b6_weights.tolist(),
        "guard_preview_checks": guard_checks,
        "certificates": {m: c.raw_dict for m, c in certs.items()},
        "delta_H_sensitivity": sensitivity_grid,
        "val_horizon_coverage": coverage,
        "summaries": summaries,
        "true_continuous_collisions_on_accepted": true_collisions,
        "mean_final_rho_m": {m: float(np.mean(v)) if v else 0.0 for m, v in mean_final_rho.items()},
        "paired_comparisons": {
            "Ours_minus_B2M": pair_ours_b2m,
            "Ours_minus_B6": pair_ours_b6,
            "Ours_minus_B2": pair_ours_b2,
            "Ours_minus_B3": pair_ours_b3,
            "Ours_minus_B4": pair_ours_b4,
        },
        "scenario_breakdown": scenario_breakdown,
    }

    report_path = os.path.join(out_dir, "ablation_report.json")
    with open(report_path, "w") as f:
        json.dump(report, f, indent=2)
    print("Saved ablation report -> {}".format(report_path))
    return report


if __name__ == "__main__":
    repo_root = os.path.abspath(os.path.join(_PKG_ROOT, "..", ".."))
    default_out = os.path.join(repo_root, "artifacts", "proposal_a_dev_20261221")
    run_ablation(default_out, delta_H=0.05, dual_iters=2)
