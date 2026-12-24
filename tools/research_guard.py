#!/usr/bin/env python3
"""Offline metadata checks. No formal reader, stage writer or production issuer."""
from datetime import datetime, timezone
from fractions import Fraction
import hashlib
import json
import math
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
ROLES = ("D_alloc", "D_cert", "D_test")
STAGES = ("DEVELOPMENT", "FROZEN", "CALIBRATION", "TESTING")
METHODS = ("Ours", "B2M", "B6")
RULE_FIELDS = """version predictor predictor_params base_scale scale_floor Q0 knots
time_parameterization width_rule proxy_qp iterations step projection normals recovery
tolerances budget randomness failure_output objects compensation scoring measurement
sampling scope""".split()


def require(ok, why):
    if not ok:
        raise ValueError(why)


def unique(pairs):
    obj = dict(pairs)
    require(len(obj) == len(pairs), "duplicate JSON key")
    return obj


def digest(obj):
    raw = json.dumps(obj, sort_keys=True, separators=(",", ":"), allow_nan=False)
    return hashlib.sha256(raw.encode()).hexdigest()


def load(path):
    obj = json.loads(path.read_text(), object_pairs_hook=unique)
    digest(obj)
    return obj


def text(value):
    return (isinstance(value, str) and value.strip() == value and
            value.lower() not in ("", "unknown", "none", "todo", "tbd", "placeholder",
                                  "not_verified", "未知", "未确认"))


def sha(value):
    return isinstance(value, str) and re.fullmatch("[0-9a-f]{64}", value)


def number(x):
    return type(x) in (float, int) and math.isfinite(x)


def check_manifest(manifest, pinned):
    """Audit public metadata only. IDs are assigned by the source registry before windowing."""
    require(sha(pinned) and digest(manifest) == pinned, "manifest changed")
    rows = manifest["episodes"]
    require(text(manifest["version"]) and isinstance(rows, list) and rows, "empty manifest")
    owners, episodes = {}, set()
    for row in rows:
        role = row["dataset_role"]
        require(role in ROLES, "dataset role")
        formal = role != "D_alloc"
        fields = ("episode_id", "scene_id", "map_source", "template_source", "motion_source",
                  "generator", "generator_version", "seed_namespace", "usage_evidence")
        require(all(text(row[k]) for k in fields), "unknown provenance")
        require(type(row["seed"]) is int and row["seed"] >= 0, "seed")
        require(sha(row["config_sha256"]) and sha(row["content_sha256"]), "source hash")
        require(row["episode_id"] not in episodes, "duplicate episode or adjacent windows")
        episodes.add(row["episode_id"])
        used = row["used_for_development"]
        require(type(used) is bool and row["history"] in ("unused", "development", "diagnostic")
                and used == (row["history"] != "unused"), "unknown/inconsistent use")
        fragments = row["future_sha256"]
        require(isinstance(fragments, list) and all(sha(x) for x in fragments), "fragment hashes")
        require(row.get("fragment_status") == ("VERIFIED" if fragments else "NOT_VERIFIED"),
                "fragment verification mismatch")
        if formal:
            require(not used and row["classification"] == "CANDIDATE" and fragments
                    and text(row["independence_evidence"]) and text(row["sampling"])
                    and row["preselected"] is True and row["complete_horizon"] is True
                    and type(row["window_count"]) is int and row["window_count"] == 1,
                    "not an independent complete candidate")
            pairs = row["object_spans"]
            require(isinstance(pairs, list) and all(text(p) for p in pairs)
                    and len(set(pairs)) == len(pairs), "object/span inventory")
        else:
            require(row["classification"] == "DEVELOPMENT_ONLY" and used, "development history")


        # A reused trajectory, map or template cannot be disguised by changing the noise seed.
        keys = [(k, row[k]) for k in ("scene_id", "map_source", "template_source",
                                       "motion_source", "content_sha256")]
        keys += [("future", f) for f in set(fragments)]
        keys.append(("generation", tuple(row[k] for k in
                     ("generator", "generator_version", "seed_namespace", "seed", "config_sha256"))))
        for key in keys:
            prior = owners.setdefault(key, (role, row["episode_id"]))
            require(prior[0] == role, "cross-split " + key[0])
            if formal and key[0] in ("scene_id", "content_sha256", "future", "generation"):
                require(prior[1] == row["episode_id"], "duplicate " + key[0])
    if any(r["dataset_role"] != "D_alloc" for r in rows):
        require(all(r["future_sha256"] for r in rows), "unresolved development fragments")
    return rows


def transition(current, target, record, *, rehearsal=False):
    """Validate a proposed record only. Never persist or authorize a real transition."""
    require(current in STAGES and target in STAGES and
            (target == "DEVELOPMENT" and current != target or
             STAGES.index(target) == STAGES.index(current)+1), "invalid transition")
    require(record.get("from") == current and record.get("to") == target
            and all(text(record.get(k)) for k in ("reason", "human_approval", "evidence",
                                                  "manifest_version", "timestamp"))
            and all(sha(record.get(k)) for k in ("rule_sha256", "manifest_sha256"))
            and re.fullmatch("[0-9a-f]{40}", record.get("git", "")), "incomplete approval")
    require(datetime.fromisoformat(record["timestamp"]).tzinfo is not None, "timezone")
    require(rehearsal is True and record.get("synthetic") is True, "formal transition disabled")
    return {"rehearsal_only": True, "record_sha256": digest(record)}


def access(state, role, purpose):
    require(state["stage"] == "DEVELOPMENT" and role == "D_alloc" and
            purpose in ("development", "diagnostic", "internal_validation"), "access denied")


def rule_hash(rule, files):
    """Hash the actual supplied implementation/configuration bytes, including untracked inputs."""
    require(rule["method"] in METHODS and rule["kind"] == "SYNTHETIC" and
            rule["complete"] is True, "only complete synthetic packages supported")
    require(all(text(rule[k]) for k in RULE_FIELDS), "missing rule component")
    deps = rule["dependencies"]
    require(isinstance(deps, dict) and deps and all(text(k) and text(v) for k,v in deps.items()),
            "dependency versions")
    require(re.fullmatch("[0-9a-f]{40}", rule["git"]), "git")
    require({"implementation", "effective_config"} <= files.keys()
            and all(text(k) and isinstance(v, bytes) and v.strip() for k,v in files.items()),
            "empty implementation/config")
    grid = rule["time_grid"]
    require(isinstance(grid, list) and len(grid) >= 2 and all(number(x) for x in grid)
            and grid[0] == 0 and all(b>a for a,b in zip(grid,grid[1:])), "time grid")
    require(number(rule["delta_H"]) and 0 < rule["delta_H"] < 1, "delta_H")
    return digest([rule, {k: hashlib.sha256(v).hexdigest() for k,v in files.items()}])


def order_statistic(scores, delta):
    require(scores and all(number(x) and x >= 0 for x in scores), "scene scores")
    require(number(delta) and 0 < delta < 1, "delta_H")
    k = math.ceil((len(scores)+1)*(1-Fraction(str(delta))))
    return k, sorted(scores)[k-1] if k <= len(scores) else None


def preview(rule, files, manifest, pinned, replay, *, issued=None):
    """Synthetic only. A replay supplies compensated upper bounds, never raw Y for width selection."""
    rows = check_manifest(manifest, pinned)
    require(manifest["synthetic"] is True and {r["dataset_role"] for r in rows} == set(ROLES),
            "synthetic split required")
    frozen = rule_hash(rule, files)
    require(replay["method"] == rule["method"] and replay["rule_sha256"] == frozen
            and replay["manifest_sha256"] == pinned, "wrong replay")
    require(all(r["sampling"] == rule["sampling"] for r in rows if r["dataset_role"] != "D_alloc"),
            "sampling mismatch")
    cert = [r for r in rows if r["dataset_role"] == "D_cert"]
    scenes = replay["scenes"]
    require(isinstance(scenes, dict) and set(scenes) == {r["scene_id"] for r in cert}, "scene roster")
    scores = []
    for row in cert:
        pairs = scenes[row["scene_id"]]
        require(isinstance(pairs, dict) and set(pairs) == set(row["object_spans"]), "missing pairs")
        values = []
        for pair in pairs.values():
            upper, width = pair["upper"], pair["b"]
            require(number(upper) and upper >= 0 and number(width) and width > 0, "invalid bound")
            values.append(upper / width)
        scores.append(max(values, default=0))
    k, q = order_statistic(scores, rule["delta_H"])
    return dict(kind="DEVELOPMENT_ONLY", formal=False, method=rule["method"], rule_sha256=frozen,
                rule_version=rule["version"], manifest_sha256=pinned, manifest_version=manifest["version"],
                calibration_sha256=digest(cert), replay_sha256=digest(replay), N=len(scores), k=k,
                q_joint=q, status="NO_FINITE_TUBE" if q is None else "FINITE",
                issued=issued or datetime.now(timezone.utc).isoformat(),
                **{key: rule[key] for key in ("delta_H", "time_grid", "objects", "predictor",
                                               "scoring", "measurement", "compensation", "sampling", "scope")})


def verify_preview(certificate, *inputs):
    require(datetime.fromisoformat(certificate["issued"]).tzinfo is not None, "certificate date")
    expected = preview(*inputs, issued=certificate["issued"])
    require(digest(expected) == digest(certificate) and expected["status"] == "FINITE",
            "invalid, stale or nonfinite development certificate")


def file_sha(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024*1024), b""):
            h.update(chunk)
    return h.hexdigest()


def audit():
    state = load(ROOT/"research/state.json")
    access(state, "D_alloc", "development")
    manifest = load(ROOT/"research/manifest.json")
    rows = check_manifest(manifest, state["manifest_sha256"])
    require(manifest["synthetic"] is False and all(r["dataset_role"] == "D_alloc" for r in rows)
            and state["transitions"] == [] and state["formal_access"] == "NOT_PROVISIONED"
            and state["D_cert"] == state["D_test"] == "NOT_CREATED"
            and state["freeze"] == "INCOMPLETE", "unexpected formal state")
    for row in rows:
        for name in ("content", "config"):
            path = (ROOT / row[name+"_path"]).resolve()
            require(ROOT/"artifacts" in path.parents and file_sha(path) == row[name+"_sha256"],
                    "development input changed")
    print(json.dumps(dict(stage=state["stage"], registered=len(rows), formal_ready=False,
                          manifest_sha256=state["manifest_sha256"], independence="NOT_VERIFIED")))


if __name__ == "__main__":
    audit()
