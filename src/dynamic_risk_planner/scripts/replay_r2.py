"""Paired D_alloc replay. Hold the proxy, normals and calibrated radii fixed across final geometries."""
import hashlib
import json
import pickle
import sys
import time
from pathlib import Path

import numpy as np

from build_dev_dataset_r2 import build_dataset
from run_ablation_r2 import valid_any
from dynamic_risk_planner.baselines import OfflineShapeB6, extract_pair_features, run_final_refinement
from dynamic_risk_planner.joint_calibrator import calibrate_method, scene_joint_score
from dynamic_risk_planner.predictor import FrozenCVPredictor
from dynamic_risk_planner.safety_refiner import SafetyRefiner
from dynamic_risk_planner.tube_shape_optimizer import DualTubeShapeOptimizer


def run(out):
    out.mkdir(parents=True, exist_ok=False)
    build_dataset(str(out))
    filename = 'd_alloc_600_r2.pkl'
    raw = (out / filename).read_bytes()
    data = pickle.loads(raw)
    original = Path(__file__).resolve().parents[3] / 'artifacts/proposal_a_dev_20261221'
    old = pickle.loads((original / filename).read_bytes())
    for split, (scenes, truths) in data.items():
        assert truths == old[split][1]
        assert [s.seed for s in scenes] == [s.seed for s in old[split][0]]
    assert len({s.seed for scenes, _ in data.values() for s in scenes}) == 600
    dev, td = data['dev']
    cal, tc = data['q_dev']
    val, tv = data['val']
    predict = FrozenCVPredictor().predict
    b6 = OfflineShapeB6()
    weights = b6.fit(dev, td, predict)
    print('600 truths identical, B6 weights', weights)
    def warm(sc, pr):
        return extract_pair_features(sc, pr) @ weights

    refs = {g: SafetyRefiner(geometry=g) for g in ('swept', 'swept_bez', 'sync')}
    proxy = refs['swept_bez']
    rules = {
        'Ours': DualTubeShapeOptimizer(proxy),
        'B2M': DualTubeShapeOptimizer(proxy, step=0),
        'B6': b6,
        'mn': DualTubeShapeOptimizer(proxy, grad_mode='maxnorm'),
        'hard': DualTubeShapeOptimizer(proxy, grad_mode='hard_only'),
        'warm': DualTubeShapeOptimizer(proxy, grad_mode='maxnorm', init_shape_fn=warm),
        'anchor': DualTubeShapeOptimizer(proxy, grad_mode='maxnorm', init_shape_fn=warm, anchor_weight=0.5),
    }

    def shape(m, sc, pr):
        if m == 'B6':
            return b6.compute_shape(sc, pr), None
        return rules[m].compute_shape(sc, pr, m)

    digest = hashlib.sha256(raw).hexdigest()
    source = hashlib.sha256()
    for path in sorted(Path(__file__).resolve().parents[1].glob('*/*.py')):
        source.update(path.read_bytes())
    certs, scores = {}, {}
    for name in rules:
        key = hashlib.sha256((source.hexdigest() + digest + name).encode()).hexdigest()
        cert, scores[name], _ = calibrate_method(
            name, cal, tc, predict, lambda s, p: shape(name, s, p)[0], 0.05, key, digest)
        assert cert.status == 'FINITE' and cert.k == 191
        certs[name] = cert
        print(name, cert.q_joint)
    (out / 'cal.json').write_text(json.dumps(dict(weights=weights.tolist(), scores=scores,
        ids=[s.scene_id for s in cal], q={m: c.q_joint for m, c in certs.items()},
        data=digest, source=source.hexdigest()), indent=2))
    rng = np.random.default_rng(20261222)
    with (out / 'attempts.jsonl').open('x') as stream:
        for i, sc in enumerate(val):
            if i % 20 == 0:
                print('val', i)
            for m in rng.permutation(list(rules)).tolist():
                t = time.perf_counter()
                pred = predict(sc)
                sh, normals = shape(m, sc, pred)
                front = (time.perf_counter() - t) * 1000
                geoms = list(refs) if m in ('Ours', 'B2M', 'B6', 'mn') else ['swept_bez']
                for g in rng.permutation(geoms).tolist():
                    t = time.perf_counter()
                    r = run_final_refinement(sc, pred, sh, certs[m], refs[g], init_normals=normals,
                        max_normal_updates=3, proxy_qp_count=sh.qp_count,
                        proxy_osqp_iters=sh.total_osqp_iters, proxy_ms=front)
                    elapsed = front + (time.perf_counter() - t) * 1000
                    score = scene_joint_score(pred, tv[sc.scene_id], sh)[0]
                    rho = [r.calibrated_tube.rho[k] for k in pred.all_keys]
                    row = dict(id=sc.scene_id, scenario=sc.scenario_type, method=m, geometry=g,
                        score=score, covered=bool(score <= certs[m].q_joint), rho=rho,
                        valid=valid_any(r), timely_valid=bool(r.accepted and elapsed <= sc.deadline_s * 1000),
                        status='REJECTED_TIMEOUT' if elapsed > sc.deadline_s * 1000 else r.status,
                        ms=elapsed, front_ms=front, verify_ms=r.verify_ms, qp=r.qp_count,
                        proxy_qp=sh.qp_count, iters=r.total_osqp_iters, final_updates=r.normal_updates,
                        proxy_updates=sh.iterations_used - int(sh.fallback_to_base),
                        recovery=sh.recovery_triggered, fallback=sh.fallback_to_base)
                    print(json.dumps(row, allow_nan=False), file=stream)
            stream.flush()


if __name__ == '__main__':
    run(Path(sys.argv[1]))
