"""Diagnose why S1-S3 hard QPs are infeasible (D_alloc only)."""
import os, pickle, sys
import numpy as np
_PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, _PKG)
from dynamic_risk_planner.predictor import FrozenCVPredictor
from dynamic_risk_planner.safety_refiner import SafetyRefiner
from dynamic_risk_planner.spline_utils import all_span_supports
from dynamic_risk_planner.tube_generator import compute_separating_normals

root = os.path.abspath(os.path.join(_PKG, "..", ".."))
data = pickle.load(open(os.path.join(root, "artifacts/proposal_a_dev_20261221/d_alloc_600.pkl"), "rb"))
scenes, _ = data["val"]
pred = FrozenCVPredictor(); ref = SafetyRefiner()
rows = {}
for sc in scenes:
    p = pred.predict(sc)
    k = np.asarray(sc.knots); sup = all_span_supports(k, sc.degree)
    om = {o.obstacle_id: o for o in sc.obstacles}
    n = compute_separating_normals(np.asarray(sc.q0), sup, p, om)
    for label, scale in (("rho0", 0.0), ("rho_c", 1.0), ("rho_2.5c", 2.5)):
        radii = {kk: scale * v for kk, v in p.base_scales.items()}
        o = ref.solve_qp(sc, p, radii, n, allow_recovery=False)
        rows.setdefault((sc.scenario_type, label), []).append(o.success)
    # static-free: drop dynamic (empty prediction keys) feasibility of base constraints
for key in sorted(rows):
    print(key, "feasible %.2f" % np.mean(rows[key]), "n=%d" % len(rows[key]))
# Is the nominal Q0 itself colliding / start inside obstacle margin?
tight = {}
for sc in scenes:
    p = pred.predict(sc)
    need = sc.robot_radius + sc.tracking_error_bound + sc.geo_margin
    d0 = min(np.linalg.norm(np.asarray(sc.start_pos) - p.cv_state[o.obstacle_id][0]) - o.radius - need for o in sc.obstacles)
    tight.setdefault(sc.scenario_type, []).append(d0)
for k, v in tight.items():
    print(k, "initial clearance min/median", round(min(v), 2), round(float(np.median(v)), 2), "neg frac", round(float(np.mean(np.array(v) < 0)), 2))
