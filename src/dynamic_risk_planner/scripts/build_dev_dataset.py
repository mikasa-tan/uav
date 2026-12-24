"""Generate the 600-scene D_alloc development dataset (200 dev / 200 q_dev / 200 val).

Covers S1 (crossing), S2 (narrow corridor), S3 (dense dynamic), and S6 (staggered/3D).
Saves strictly to artifacts/proposal_a_dev_20261221/ (NEVER touches formal D_cert/D_test).
"""

import json
import os
import pickle
import sys

_PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if _PKG_ROOT not in sys.path:
    sys.path.insert(0, _PKG_ROOT)

from dynamic_risk_planner.scenario_generator import generate_scene  # noqa: E402


def build_dataset(out_dir: str, per_split: int = 200, base_seed: int = 20261221) -> dict:
    os.makedirs(out_dir, exist_ok=True)
    # 50 scenes per scenario type (S1, S2, S3, S6) in each 200-scene split
    scenario_cycle = ("S1", "S2", "S3", "S6")
    splits = ("dev", "q_dev", "val")
    data = {}
    counts = {}

    seed = base_seed
    for split in splits:
        scenes = []
        truths = {}
        type_counts = {s: 0 for s in scenario_cycle}
        for i in range(per_split):
            stype = scenario_cycle[i % len(scenario_cycle)]
            sid = "{}_{}_{:03d}".format(split, stype, i)
            eid = "ep_{}".format(sid)
            sc, tr = generate_scene(
                scene_id=sid, episode_id=eid, scenario_type=stype,
                seed=seed, split=split,
                horizon=3.0, num_spans=12, degree=3,
                robot_radius=0.40, tracking_error_bound=0.03, geo_margin=0.02,
                max_vel_axis=1.0, max_acc_axis=1.0,
            )
            scenes.append(sc)
            truths[sid] = tr
            type_counts[stype] += 1
            seed += 1
        data[split] = (scenes, truths)
        counts[split] = type_counts

    pkl_path = os.path.join(out_dir, "d_alloc_600.pkl")
    with open(pkl_path, "wb") as f:
        pickle.dump(data, f)

    meta = {
        "purpose": "D_alloc development mechanism ablation ONLY (not formal D_cert/D_test)",
        "horizon_s": 3.0,
        "num_spans": 12,
        "max_vel_axis": 1.0,
        "max_acc_axis": 1.0,
        "robot_radius": 0.40,
        "tracking_error_bound": 0.03,
        "geo_margin": 0.02,
        "base_seed": base_seed,
        "counts": counts,
        "dataset_path": pkl_path,
    }
    meta_path = os.path.join(out_dir, "dataset_meta.json")
    with open(meta_path, "w") as f:
        json.dump(meta, f, indent=2)
    print("Built 600-scene D_alloc dataset -> {}".format(pkl_path))
    return meta


if __name__ == "__main__":
    repo_root = os.path.abspath(os.path.join(_PKG_ROOT, "..", ".."))
    default_out = os.path.join(repo_root, "artifacts", "proposal_a_dev_20261221")
    build_dataset(default_out)
