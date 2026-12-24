"""Synthetic counterexamples only. No simulation or formal split access."""
import copy
import json
from pathlib import Path
import tempfile
import unittest

import research_guard as g


def row(i, role):
    dev = role == "D_alloc"
    return dict(dataset_role=role, episode_id=f"e{i}", scene_id=f"s{i}",
                seed=42, seed_namespace=f"fixture-{i}", generator="fixture", generator_version="v1",
                map_source=f"map{i}", template_source=f"tpl{i}", motion_source=f"path{i}",
                config_sha256=g.digest("common"), content_sha256=g.digest(i),
                fragment_status="VERIFIED", future_sha256=[g.digest(["fragment", i])], used_for_development=dev,
                history="development" if dev else "unused", usage_evidence=f"ledger{i}",
                independence_evidence=f"split{i}", classification="DEVELOPMENT_ONLY" if dev else "CANDIDATE",
                sampling="first eligible start", window_count=1, preselected=True,
                complete_horizon=True, object_spans=["a/0", "a/1", "b/0"])


def fixture(method="Ours", delta=0.5):
    m = dict(synthetic=True, version="fixture-1", episodes=[
        row(0,"D_alloc"), row(1,"D_cert"), row(2,"D_cert"), row(3,"D_test")])
    m["episodes"][2]["object_spans"] = []
    rule = {k:"synthetic-v1" for k in g.RULE_FIELDS}
    rule.update(kind="SYNTHETIC", method=method, complete=True, git="1"*40, time_grid=[0,1,2],
                dependencies={"python":"3.8"}, sampling="first eligible start", delta_H=delta)
    files = dict(implementation=b"synthetic solver", effective_config=b"fixture=1")
    width = 1+g.METHODS.index(method)
    pairs = {k:dict(upper=v, b=width) for k,v in zip(m["episodes"][1]["object_spans"], [2,3,1])}
    pin = g.digest(m)
    return rule, files, m, pin, dict(method=method, rule_sha256=g.rule_hash(rule, files),
        manifest_sha256=pin, scenes={"s1":pairs, "s2":{}})


class Governance(unittest.TestCase):
    def test_split_source_and_history(self):
        m = fixture()[2]
        self.assertEqual(len(g.check_manifest(m, g.digest(m))), 4)
        for field in ("episode_id","scene_id","map_source","template_source","motion_source",
                      "future_sha256","content_sha256","seed_namespace"):
            with self.subTest(field=field), self.assertRaises(ValueError):
                bad = copy.deepcopy(m)
                target = bad["episodes"][3]
                target[field] = bad["episodes"][0][field]
                if field != "seed_namespace":
                    target["seed"] += 1
                g.check_manifest(bad,g.digest(bad))
        for field,value in (("history","unknown"),("history","development"),("used_for_development",True),
                            ("window_count",2),("complete_horizon",False),("preselected",False),
                            ("motion_source","unknown"),("independence_evidence",""),("future_sha256",[])):
            with self.subTest(field=field), self.assertRaises(ValueError):
                bad = copy.deepcopy(m)
                bad["episodes"][1][field] = value
                g.check_manifest(bad,g.digest(bad))

    def test_unverified_fragments(self):
        for index in (0, 1, 3):
            m = fixture()[2]
            m["episodes"][index]["fragment_status"] = "NOT_VERIFIED"
            with self.assertRaises(ValueError):
                g.check_manifest(m, g.digest(m))
        m = fixture()[2]
        m["episodes"][0].update(fragment_status="NOT_VERIFIED", future_sha256=[])
        with self.assertRaises(ValueError):
            g.check_manifest(m, g.digest(m))

    def test_pin_and_json(self):
        _,_,m,pin,_ = fixture()
        m["episodes"][1]["seed"] += 1
        with self.assertRaises(ValueError):
            g.check_manifest(m,pin)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"data.json"
            for raw in ('{"a":1,"a":2}','{"a":1e999}','{"a":NaN}'):
                path.write_text(raw)
                with self.assertRaises(ValueError):
                    g.load(path)

    def test_stages_and_logical_access(self):
        state = dict(stage="DEVELOPMENT")
        g.access(state,"D_alloc","diagnostic")
        for role in ["D_cert","D_test"]:
            with self.assertRaises(ValueError):
                g.access(state,role,"development")
        with self.assertRaises(ValueError):
            g.access(state,"D_cert","calibration")
        record = {"from":"DEVELOPMENT","to":"FROZEN","reason":"fixture","human_approval":"mock",
                  "evidence":"fixture-1","manifest_version":"v1","manifest_sha256":"1"*64,
                  "timestamp":"2026-12-15T00:00:00+00:00","git":"2"*40,"rule_sha256":"3"*64,
                  "synthetic":True}
        with self.assertRaises(ValueError):
            g.transition("DEVELOPMENT","CALIBRATION",record,rehearsal=True)
        for old,new in zip(g.STAGES,g.STAGES[1:]):
            record.update({"from":old,"to":new})
            with self.assertRaises(ValueError):
                g.transition(old,new,record)
            with self.assertRaises(ValueError):
                g.transition(old,new,dict(record,human_approval=""),rehearsal=True)
            self.assertTrue(g.transition(old,new,record,rehearsal=True)["rehearsal_only"])
        self.assertEqual(state["stage"],"DEVELOPMENT")

    def test_scene_max_and_independent_methods(self):
        results = []
        for method in g.METHODS:
            inputs = fixture(method)
            cert = g.preview(*inputs)
            g.verify_preview(cert,*inputs)
            self.assertEqual((cert["N"],cert["k"],cert["formal"]), (2,2,False))
            results.append(cert["q_joint"])
            with self.assertRaises(ValueError):
                g.verify_preview(cert,*fixture(g.METHODS[(g.METHODS.index(method)+1)%3]))
        self.assertEqual(results,[3,1.5,1])
        self.assertEqual(g.order_statistic([.2]*999,.05),(950,.2))

    def test_no_finite_tube(self):
        inputs = fixture(delta=.05)
        cert = g.preview(*inputs)
        self.assertEqual((cert["k"],cert["status"],cert["q_joint"]),(3,"NO_FINITE_TUBE",None))
        json.dumps(cert,allow_nan=False)
        with self.assertRaises(ValueError):
            g.verify_preview(cert,*inputs)

    def test_rule_drift(self):
        inputs = fixture()
        cert = g.preview(*inputs)
        for name in g.RULE_FIELDS:
            with self.subTest(name=name), self.assertRaises(ValueError):
                changed = copy.deepcopy(inputs)
                changed[0][name] = "v2"
                g.verify_preview(cert,*changed)
        for index,field,value in [(1,"implementation",b"new"),(1,"effective_config",b"x=2"),
                                  (0,"dependencies",{"python":"3.9"}),(0,"time_grid",[0,1,3]),
                                  (0,"complete",False),(0,"step","TBD"),(0,"kind","FORMAL"),
                                  (4,"method","B6")]:
            with self.subTest(field=field), self.assertRaises(ValueError):
                changed = copy.deepcopy(inputs)
                changed[index][field] = value
                g.verify_preview(cert,*changed)
        for field,value in [("formal",True),("q_joint",1),("N",3),("manifest_sha256","4"*64)]:
            with self.assertRaises(ValueError):
                g.verify_preview(dict(cert,**{field:value}),*inputs)

    def test_missing_and_invalid(self):
        for key in ("s1","s2"):
            inputs = fixture()
            del inputs[-1]["scenes"][key]
            with self.assertRaises(ValueError):
                g.preview(*inputs)
        for value in [None,dict(upper=-1,b=1),dict(upper=float("inf"),b=1),dict(upper=1,b=0),
                      dict(upper=1,b=True),dict(b=1)]:
            inputs = fixture()
            pairs = inputs[-1]["scenes"]["s1"]
            if value is None:
                del pairs["a/1"]
            else:
                pairs["a/1"] = value
            with self.assertRaises((ValueError,KeyError)):
                g.preview(*inputs)


if __name__ == "__main__":
    unittest.main(verbosity=2)
