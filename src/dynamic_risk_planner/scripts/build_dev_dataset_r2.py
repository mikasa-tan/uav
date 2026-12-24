"""Build the round-2 D_alloc development dataset (new seeds; round-1 'val' is NOT reused for selection).

Difficulty tiers are a development device: they reshape the *scenario generator* so that the pipeline operates in
a discriminative band. They use only X-side rules (speed/size/maneuver scaling and an X-only start-clearance
filter) applied identically to dev / q_dev / val. Nothing here touches formal D_cert / D_test.
"""
import json
import os
import pickle
import sys

_PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if _PKG_ROOT not in sys.path:
    sys.path.insert(0, _PKG_ROOT)

from dynamic_risk_planner.scenario_generator import generate_scene  # noqa: E402

# tier: (speed_scale, radius_scale, accel_scale, min_start_clearance or None)
TIERS = {
    "base": (1.0, 1.0, 1.0, None),
    "mid": (0.6, 0.8, 0.5, 0.8),
    "easy": (0.5, 0.7, 0.3, 1.0),
}
TIER_MAP = {"S1": "mid", "S2": "mid", "S3": "mid", "S6": "base"}
SCENARIOS = ("S1", "S2", "S3", "S6")


def build_dataset(out_dir, per_split=200, base_seed=20261222, tier_map=None):
    tier_map = dict(TIER_MAP if tier_map is None else tier_map)
    os.makedirs(out_dir, exist_ok=True)
    data, counts, seed = {}, {}, base_seed
    for split in ("dev", "q_dev", "val"):
        scenes, truths = [], {}
        counts[split] = {s: 0 for s in SCENARIOS}
        for i in range(per_split):
            stype = SCENARIOS[i % len(SCENARIOS)]
            sp, rd, ac, msc = TIERS[tier_map[stype]]
            sid = "r2_{}_{}_{:03d}".format(split, stype, i)
            sc, tr = generate_scene(
                sid, "ep_" + sid, stype, split=split, seed=seed, horizon=3.0, num_spans=12, degree=3,
                speed_scale=sp, radius_scale=rd, accel_scale=ac, min_start_clearance=msc,
                corridor_scale=(1.6 if (stype == "S2" and tier_map[stype] != "base") else 1.0),
            )
            scenes.append(sc)
            truths[sid] = tr
            counts[split][stype] += 1
            seed += 7
        data[split] = (scenes, truths)
    path = os.path.join(out_dir, "d_alloc_600_r2.pkl")
    with open(path, "wb") as f:
        pickle.dump(data, f)
    meta = {
        "purpose": "D_alloc round-2 development mechanism ablation ONLY (not formal D_cert/D_test)",
        "base_seed": base_seed, "tier_map": tier_map,
        "tiers": {k: list(v) for k, v in TIERS.items()}, "counts": counts, "dataset_path": path,
    }
    with open(os.path.join(out_dir, "dataset_meta_r2.json"), "w") as f:
        json.dump(meta, f, indent=2)
    print("Built round-2 dataset ->", path, tier_map)
    return meta


if __name__ == "__main__":
    root = os.path.abspath(os.path.join(_PKG_ROOT, "..", ".."))
    build_dataset(os.path.join(root, "artifacts", "proposal_a_dev_20261221"))
