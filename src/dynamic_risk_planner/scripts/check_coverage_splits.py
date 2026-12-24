"""G1 check: repeated random 200/200 calibrate/test splits over the pooled round-2 D_alloc scenes.

Pooled scenes share one generator (same tier map), so any split is exchangeable by construction. This separates
single-split sampling noise from systematic under-coverage. DEVELOPMENT diagnostic only.
"""
import json, os, pickle, sys
import numpy as np
_PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, _PKG)
from dynamic_risk_planner.joint_calibrator import conformal_order_statistic, scene_joint_score
from dynamic_risk_planner.predictor import FrozenCVPredictor
from dynamic_risk_planner.safety_refiner import SafetyRefiner
from dynamic_risk_planner.tube_shape_optimizer import DualTubeShapeOptimizer
from dynamic_risk_planner.baselines import _base_shape

root = os.path.abspath(os.path.join(_PKG, "..", ".."))
out = os.path.join(root, "artifacts", "proposal_a_dev_20261221")
data = pickle.load(open(os.path.join(out, "d_alloc_600_r2.pkl"), "rb"))
scenes, truths = [], {}
for sp in ("dev", "q_dev", "val"):
    scenes += data[sp][0]; truths.update(data[sp][1])
pred = FrozenCVPredictor()
preds = [pred.predict(s) for s in scenes]
ref = SafetyRefiner(geometry="swept_bez")
rules = {
    "B2M": lambda s, p: _base_shape("B2M", p),
    "Ours": lambda s, p: DualTubeShapeOptimizer(ref, 2, 0.25, 0.5, 1.0, "clip10").compute_shape(s, p, "Ours")[0],
    "Ours-mn": lambda s, p: DualTubeShapeOptimizer(ref, 2, 0.25, 0.5, 1.0, "maxnorm").compute_shape(s, p, "Ours-mn")[0],
}
rng = np.random.default_rng(20261222)
perms = [rng.permutation(len(scenes)) for _ in range(1000)]
report = {}
for name, fn in rules.items():
    scores = np.array([scene_joint_score(p, truths[s.scene_id], fn(s, p))[0] for s, p in zip(scenes, preds)])
    covs = []
    for perm in perms:
        cal, test = scores[perm[:200]], scores[perm[200:400]]
        _, q, _ = conformal_order_statistic(list(cal), 0.05)
        covs.append(float(np.mean(test <= q + 1e-12)))
    covs = np.array(covs)
    report[name] = {"mean_cov": float(covs.mean()), "p05": float(np.percentile(covs, 5)),
                    "p95": float(np.percentile(covs, 95)), "frac_below_0.93": float(np.mean(covs < 0.93)),
                    "pool_score_p95": float(np.percentile(scores, 95))}
    print(name, {k: round(v, 4) for k, v in report[name].items()}, flush=True)
json.dump(report, open(os.path.join(out, "coverage_repeated_splits_r2.json"), "w"), indent=2)
