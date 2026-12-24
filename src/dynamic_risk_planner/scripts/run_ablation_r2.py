"""Round-2 D_alloc mechanism ablation: variants, matched B2M, exact-score B6, and the geometry 2x2 factorial.

Geometries: swept (literal Scheme A, B-spline hull) | swept_bez (swept support, Bezier hull)
            | sync_bs (same-time relative, B-spline hull) | sync (same-time relative, Bezier hull = Scheme B).
All numbers are DEVELOPMENT diagnostics on D_alloc; nothing here is a formal calibration or test.
"""
import json
import os
import pickle
import sys
import time
from typing import Callable, Dict, List

import numpy as np

_PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if _PKG_ROOT not in sys.path:
    sys.path.insert(0, _PKG_ROOT)

from dynamic_risk_planner.baselines import (  # noqa: E402
    OfflineShapeB6, extract_pair_features, run_final_refinement,
)
from dynamic_risk_planner.continuous_verifier import evaluate_true_continuous_collision  # noqa: E402
from dynamic_risk_planner.execution_monitor import paired_difference_ci, summarize_results  # noqa: E402
from dynamic_risk_planner.guard_bridge import (  # noqa: E402
    build_synthetic_manifest, build_synthetic_rule_package, issue_and_verify_preview,
)
from dynamic_risk_planner.joint_calibrator import (  # noqa: E402
    calibrate_method, conformal_order_statistic, evaluate_horizon_coverage,
)
from dynamic_risk_planner.predictor import FrozenCVPredictor  # noqa: E402
from dynamic_risk_planner.safety_refiner import SafetyRefiner  # noqa: E402
from dynamic_risk_planner.tube_shape_optimizer import DualTubeShapeOptimizer  # noqa: E402

FULL_GEOMS = ("swept", "swept_bez")
ALL_GEOMS = ("swept", "swept_bez", "sync_bs", "sync")
MAX_FINAL_UPDATES = 3


def valid_any(r) -> bool:
    v = r.verification
    return bool(r.control_points is not None and v is not None and v.dynamic_ok and v.static_ok
                and v.dynamics_ok and v.initial_c2_ok and v.cert_ok)


def run(out_dir: str, delta_H: float = 0.05, L: int = 2, dataset: str = "d_alloc_600_r2.pkl") -> dict:
    t_wall = time.perf_counter()
    with open(os.path.join(out_dir, dataset), "rb") as f:
        data = pickle.load(f)
    dev_s, dev_t = data["dev"]
    qd_s, qd_t = data["q_dev"]
    val_s, val_t = data["val"]
    truths = dict(dev_t); truths.update(qd_t); truths.update(val_t)

    predictor = FrozenCVPredictor()
    preds = {sc.scene_id: predictor.predict(sc) for sc in dev_s + qd_s + val_s}
    predict_fn = lambda sc: preds[sc.scene_id]  # noqa: E731  (pure function of X, cached)

    print("[1/6] Fitting B6 on dev only with exact compensated scores + exact order statistic ...")
    b6 = OfflineShapeB6(log_scale_max=0.50)
    w6 = b6.fit(dev_s, truths, predict_fn, delta_H=delta_H)
    print("      B6 weights", np.round(w6, 3).tolist(), "dev loss", round(b6.fit_loss, 4))
    warm_fn = lambda sc, pr: extract_pair_features(sc, pr) @ b6.weights  # noqa: E731

    # --- pipeline registry: (method, geometry) -> shape function returning (TubeShape, normals) ---
    refiners = {g: SafetyRefiner(geometry=g) for g in ALL_GEOMS}
    pipes = {}
    for g in ALL_GEOMS:
        r = refiners[g]
        pipes[("Ours", g)] = DualTubeShapeOptimizer(r, L, 0.25, 0.50, 1.0, "clip10")
        pipes[("B2M", g)] = DualTubeShapeOptimizer(r, L, 0.0, 0.50, 1.0, "clip10")  # matched effort, v stays 0
        pipes[("B6", g)] = b6
    for g in FULL_GEOMS:
        r = refiners[g]
        pipes[("Ours-mn", g)] = DualTubeShapeOptimizer(r, L, 0.25, 0.50, 1.0, "maxnorm")
        pipes[("Ours-warm", g)] = DualTubeShapeOptimizer(r, L, 0.25, 0.50, 1.0, "maxnorm", init_shape_fn=warm_fn)

    shape_cache = {}

    def get_shape(method, g, sc):
        key = (method, g, sc.scene_id)
        if key not in shape_cache:
            pipe = pipes[(method, g)]
            if method == "B6":
                shape_cache[key] = (pipe.compute_shape(sc, preds[sc.scene_id]), None)
            else:
                shape_cache[key] = pipe.compute_shape(sc, preds[sc.scene_id], method)
        return shape_cache[key]

    # guard manifest (synthetic) once
    keys_map = {sid: p.all_keys for sid, p in preds.items()}
    manifest, pinned = build_synthetic_manifest(dev_s, qd_s, val_s, keys_map)
    with open(os.path.join(_PKG_ROOT, "config", "default_proposal_a.yaml"), "rb") as f:
        cfg_bytes = f.read()
    with open(os.path.join(_PKG_ROOT, "dynamic_risk_planner", "tube_shape_optimizer.py"), "rb") as f:
        impl_bytes = f.read()

    print("[2/6] Independent calibration on q_dev for every (method, geometry) ...")
    certs, cal_scores, guard = {}, {}, {}
    for (m, g) in pipes:
        rule_sha = "dev_{}_{}_{}".format(m, g, pinned[:12])
        grule = gfiles = None
        if m in ("Ours", "B2M", "B6") and g == "swept_bez":
            grule, gfiles, rule_sha = build_synthetic_rule_package(
                m, delta_H, [0.0, 0.25, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0], cfg_bytes, impl_bytes + g.encode())
        cert, scores, replay = calibrate_method(
            m, qd_s, truths, predict_fn, lambda sc, pr, m=m, g=g: get_shape(m, g, sc)[0],
            delta_H, rule_sha, pinned)
        certs[(m, g)], cal_scores[(m, g)] = cert, scores
        if grule is not None:
            gc = issue_and_verify_preview(grule, gfiles, manifest, pinned, replay)
            guard["{}|{}".format(m, g)] = {"status": gc["status"], "q_joint": gc["q_joint"]}
        print("      {:<10s} {:<9s} q={:.3f}".format(m, g, cert.q_joint if cert.q_joint else float("inf")))

    print("[3/6] Running final refinement on dev and val ...")
    results = {sp: {k: [] for k in pipes} for sp in ("dev", "val")}
    coll = {k: 0 for k in pipes}
    n_valid = {k: 0 for k in pipes}
    for split, scenes in (("dev", dev_s), ("val", val_s)):
        for sc in scenes:
            tr = truths[sc.scene_id]
            t_arr = np.asarray(tr.times, float)
            pdict = {o: np.asarray(p, float) for o, p in tr.positions.items()}
            for (m, g) in pipes:
                shape, nrm = get_shape(m, g, sc)
                res = run_final_refinement(
                    sc, preds[sc.scene_id], shape, certs[(m, g)], refiners[g], init_normals=nrm or None,
                    max_normal_updates=MAX_FINAL_UPDATES, proxy_qp_count=shape.qp_count,
                    proxy_osqp_iters=shape.total_osqp_iters, proxy_ms=shape.solve_ms)
                results[split][(m, g)].append(res)
                if split == "val" and valid_any(res):
                    n_valid[(m, g)] += 1
                    if evaluate_true_continuous_collision(res.control_points, sc, t_arr, pdict)[0]:
                        coll[(m, g)] += 1
    # B5: Ours' calibrated radii, discrete-time final constraints (swept geometries only)
    b5 = {g: {"dev": [], "val": []} for g in FULL_GEOMS}
    for g in FULL_GEOMS:
        for split, scenes in (("dev", dev_s), ("val", val_s)):
            for sc in scenes:
                shape, nrm = get_shape("Ours", g, sc)
                b5[g][split].append(run_final_refinement(
                    sc, preds[sc.scene_id], shape, certs[("Ours", g)], refiners[g], init_normals=nrm or None,
                    max_normal_updates=0, proxy_qp_count=shape.qp_count, proxy_osqp_iters=shape.total_osqp_iters, proxy_ms=shape.solve_ms,
                    discrete_b5=True))

    print("[4/6] Summaries, paired effects, coverage ...")
    def rate(rs, f=lambda r: r.accepted and r.timely):
        return float(np.mean([1.0 if f(r) else 0.0 for r in rs]))

    table = {}
    for (m, g) in pipes:
        cert = certs[(m, g)]
        sd, sv = results["dev"][(m, g)], results["val"][(m, g)]
        cov = evaluate_horizon_coverage(val_s, truths, predict_fn, lambda sc, pr, m=m, g=g: get_shape(m, g, sc)[0], cert)
        rho_mean = float(np.mean([np.mean(list(r.calibrated_tube.rho.values())) for r in sv if r.calibrated_tube]))
        prox_rho = []
        for sc, r in zip(val_s, sv):
            if r.calibrated_tube and r.calibrated_tube.all_keys:
                prox = extract_pair_features(sc, preds[sc.scene_id])[:, 3]
                rho = np.asarray([r.calibrated_tube.rho[k] for k in r.calibrated_tube.all_keys])
                prox_rho.append(float(np.sum(prox * rho) / max(np.sum(prox), 1e-9)))
        table["{}|{}".format(m, g)] = {
            "q_joint": cert.q_joint, "val_coverage": cov["covered_rate"],
            "mean_rho_m": rho_mean, "proximity_weighted_rho_m": float(np.mean(prox_rho)),
            "dev_valid_ignoring_deadline": rate(sd, valid_any), "val_valid_ignoring_deadline": rate(sv, valid_any),
            "val_timely_valid_rate": rate(sv), "val_summary": summarize_results(sv),
            "true_collisions_on_valid_val": coll[(m, g)], "n_valid_val": n_valid[(m, g)],
        }
    for g in FULL_GEOMS:
        table["B5|{}".format(g)] = {
            "dev_valid_ignoring_deadline": rate(b5[g]["dev"], valid_any),
            "val_timely_valid_rate": rate(b5[g]["val"]),
            "val_valid_ignoring_deadline": rate(b5[g]["val"], valid_any)}

    def paired(a, b, split="val", f=valid_any):
        ra, rb = results[split][a], results[split][b]
        ya = np.array([1.0 if f(r) else 0.0 for r in ra]); yb = np.array([1.0 if f(r) else 0.0 for r in rb])
        d = ya - yb
        rng = np.random.default_rng(20261222)
        boots = [float(np.mean(d[rng.integers(0, len(d), len(d))])) for _ in range(2000)]
        return {"diff": float(d.mean()), "ci95": [float(np.percentile(boots, 2.5)), float(np.percentile(boots, 97.5))],
                "a_only": int(np.sum((ya == 1) & (yb == 0))), "b_only": int(np.sum((ya == 0) & (yb == 1)))}

    effects = {}
    for g in ALL_GEOMS:
        effects["Ours-B2M|" + g] = paired(("Ours", g), ("B2M", g))
        effects["B6-B2M|" + g] = paired(("B6", g), ("B2M", g))
        effects["Ours-B6|" + g] = paired(("Ours", g), ("B6", g))
    for v in ("Ours-mn", "Ours-warm"):
        for g in FULL_GEOMS:
            effects["{}-B2M|{}".format(v, g)] = paired((v, g), ("B2M", g))
            effects["{}-B6|{}".format(v, g)] = paired((v, g), ("B6", g))
    # geometry effects holding the width rule fixed (the G3 attribution)
    for m in ("B2M", "B6", "Ours"):
        effects["geom swept_bez-swept|" + m] = paired((m, "swept_bez"), (m, "swept"))
        effects["geom sync_bs-swept|" + m] = paired((m, "sync_bs"), (m, "swept"))
        effects["geom sync-swept_bez|" + m] = paired((m, "sync"), (m, "swept_bez"))
        effects["geom sync-sync_bs|" + m] = paired((m, "sync"), (m, "sync_bs"))

    variants = ("Ours", "Ours-mn", "Ours-warm")
    sel = max(variants, key=lambda v: (table["{}|swept_bez".format(v)]["dev_valid_ignoring_deadline"], v == "Ours"))
    per_type = {}
    for g in FULL_GEOMS:
        for stype in ("S1", "S2", "S3", "S6"):
            idx = [i for i, sc in enumerate(val_s) if sc.scenario_type == stype]
            per_type["{}|{}".format(g, stype)] = {
                m: float(np.mean([1.0 if valid_any(results["val"][(m, g)][i]) else 0.0 for i in idx]))
                for m in ("B2M", "B6") + variants}

    report = {
        "kind": "D_ALLOC_DEVELOPMENT_DIAGNOSTIC_ONLY", "round": 2, "formal_guarantee": False,
        "delta_H": delta_H, "dual_iterations": L, "final_normal_update_budget": MAX_FINAL_UPDATES,
        "b6_weights": w6.tolist(), "b6_dev_loss": b6.fit_loss,
        "variant_selected_on_dev_under_swept_bez": sel,
        "guard_preview_checks": guard, "table": table, "paired_effects_val": effects,
        "val_valid_rate_by_scenario": per_type,
        "elapsed_wall_s": time.perf_counter() - t_wall,
        "notes": ["All rates are over ALL attempts (no exclusions).",
                  "valid_ignoring_deadline separates geometric validity from Python wall-clock; timely uses 90 ms.",
                  "B2M is matched-effort: same L proxy QPs/normal updates, step=0 so b=c.",
                  "Variant selection used dev outcomes only; val reports all variants (multiplicity: 3 variants)."],
    }
    path = os.path.join(out_dir, "ablation_report_r2.json")
    with open(path, "w") as f:
        json.dump(report, f, indent=2)
    print("[5/6] saved", path, "[6/6] selected variant:", sel)
    return report


if __name__ == "__main__":
    root = os.path.abspath(os.path.join(_PKG_ROOT, "..", ".."))
    run(os.path.join(root, "artifacts", "proposal_a_dev_20261221"))
