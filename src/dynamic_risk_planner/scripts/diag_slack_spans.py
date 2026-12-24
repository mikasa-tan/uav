"""Where do rho=0 recovery slacks concentrate? (D_alloc only)"""
import os, pickle, sys
import numpy as np
_PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, _PKG)
from dynamic_risk_planner.predictor import FrozenCVPredictor
from dynamic_risk_planner.safety_refiner import SafetyRefiner
from dynamic_risk_planner.spline_utils import all_span_supports
from dynamic_risk_planner.tube_generator import compute_separating_normals, swept_support_upper_bound, total_inflation_margin

root = os.path.abspath(os.path.join(_PKG, "..", ".."))
data = pickle.load(open(os.path.join(root, "artifacts/proposal_a_dev_20261221/d_alloc_600.pkl"), "rb"))
scenes, _ = data["val"]
pred = FrozenCVPredictor(); ref = SafetyRefiner()
hist = {}
inf_cause = {"vel_acc_only": 0, "total": 0}
for sc in scenes:
    if sc.scenario_type not in ("S1", "S3"): continue
    p = pred.predict(sc)
    k = np.asarray(sc.knots); sup = all_span_supports(k, sc.degree)
    om = {o.obstacle_id: o for o in sc.obstacles}
    q0 = np.asarray(sc.q0)
    n = compute_separating_normals(q0, sup, p, om)
    # Is the DYNAMICS-ONLY problem (no obstacles) feasible?
    class P2: pass
    import copy
    p_empty = copy.copy(p); object.__setattr__(p_empty, "all_keys", ())
    o0 = ref.solve_qp(sc, p_empty, {}, {}, allow_recovery=False)
    inf_cause["total"] += 1
    inf_cause["vel_acc_only"] += (not o0.success)
    o = ref.solve_qp(sc, p, {kk: 0.0 for kk in p.all_keys}, n, allow_recovery=True)
    if not o.success: continue
    c = o.ctrl
    for key in p.all_keys:
        oid, s = key; (t0, t1), js = sup[s]
        po, vo = p.cv_state[oid]
        h = swept_support_upper_bound(po, vo, t0, t1, n[key])
        tot = total_inflation_margin(om[oid], sc, 0.0)
        viol = (h + tot) - float(np.min(c[list(js)] @ n[key]))
        hist.setdefault(s, []).append(max(viol, 0.0))
print("dynamics-only (no obstacle) infeasible:", inf_cause)
for s in sorted(hist):
    a = np.array(hist[s]); print("span", s, "viol>1e-4 frac %.2f mean %.3f" % (np.mean(a > 1e-4), a.mean()))
