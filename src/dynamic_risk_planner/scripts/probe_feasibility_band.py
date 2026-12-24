"""Feasibility-band probe with a per-tier calibrated q (D_alloc dev only).

For each (scenario, tier) we draw 60 calibration scenes (b = c, exact order statistic at delta_H=0.05) to get a
tier-appropriate q, then measure geometry-valid rates for B2M-matched pipelines on 20 fresh scenes.
"""
import os, sys
import numpy as np
_PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, _PKG)
from dynamic_risk_planner.baselines import _base_shape, run_final_refinement
from dynamic_risk_planner.joint_calibrator import conformal_order_statistic, scene_joint_score
from dynamic_risk_planner.predictor import FrozenCVPredictor
from dynamic_risk_planner.safety_refiner import SafetyRefiner
from dynamic_risk_planner.scenario_generator import generate_scene
from dynamic_risk_planner.tube_shape_optimizer import DualTubeShapeOptimizer
from dynamic_risk_planner.types import Certificate

# tier: (speed_scale, radius_scale, accel_scale, min_start_clearance)
TIERS = {"base": (1.0, 1.0, 1.0, 0.0), "mid": (0.6, 0.8, 0.5, 0.8), "easy": (0.5, 0.7, 0.3, 1.0)}
pred = FrozenCVPredictor()
n = int(sys.argv[1]) if len(sys.argv) > 1 else 20
STS = (sys.argv[2] if len(sys.argv) > 2 else 'S1,S2,S3,S6').split(',')
GEOMS = (sys.argv[3] if len(sys.argv) > 3 else 'swept,swept_bez,sync_bs,sync').split(',')
CORR = float(sys.argv[4]) if len(sys.argv) > 4 else 1.0
ONLY_TIERS = (sys.argv[5] if len(sys.argv) > 5 else 'base,mid,easy').split(',')


def gen(st, tier, i, base):
    sp, rd, ac, msc = TIERS[tier]
    return generate_scene("p_%s_%s_%d" % (st, tier, base + i), "e", st, split="dev", speed_scale=sp,
                          radius_scale=rd, accel_scale=ac, corridor_scale=CORR, min_start_clearance=(msc if msc > 0 else None),
                          seed=base + i)


for st in STS:
    row = {}
    for tier in [t for t in TIERS if t in ONLY_TIERS]:
        try:
            scores = []
            for i in range(60):
                sc, tr = gen(st, tier, i, 50000)
                p = pred.predict(sc)
                scores.append(scene_joint_score(p, tr, _base_shape("B2M", p))[0])
            _, q, _ = conformal_order_statistic(scores, 0.05)
        except RuntimeError:
            row[tier] = "gen-fail"
            continue
        res = []
        for geometry in GEOMS:
            ref = SafetyRefiner(geometry=geometry)
            opt0 = DualTubeShapeOptimizer(ref, iterations=2, step=0.0)
            ok = 0
            for i in range(n):
                sc, _ = gen(st, tier, i, 7000)
                p = pred.predict(sc)
                shape, nrm = opt0.compute_shape(sc, p, "B2M")
                cert = Certificate("DEVELOPMENT_ONLY", False, "B2M", 0.05, 60, 58, q, "FINITE", "x", "y")
                r = run_final_refinement(sc, p, shape, cert, ref, init_normals=nrm, max_normal_updates=3,
                                         proxy_qp_count=shape.qp_count, proxy_ms=shape.solve_ms)
                v = r.verification
                ok += int(r.control_points is not None and v is not None and v.dynamic_ok and v.static_ok
                          and v.dynamics_ok and v.initial_c2_ok)
            res.append("%s=%.2f" % (geometry, ok / n))
        row[tier] = "q=%.2f %s" % (q, " ".join(res))
    print(st, row, flush=True)
