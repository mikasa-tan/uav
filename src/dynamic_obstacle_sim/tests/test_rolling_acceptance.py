import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest.mock import patch

spec=importlib.util.spec_from_file_location('rolling_audit',Path(__file__).parents[1]/'tools/analyze_rolling_planner.py')
audit=importlib.util.module_from_spec(spec);spec.loader.exec_module(audit)


class AuditTests(unittest.TestCase):
    def test_deadlines_and_fallbacks_are_not_hidden_as_fresh_successes(self):
        rows=[dict(wall_start=1.+i*.1,cycle_ms=120 if i==2 else 30,submit_ms=25,
                   status=status,reason='reason',baseline_status='NOMINAL_CONFLICT',deadline_miss=i==2)
              for i,status in enumerate(('DYNAMIC_CANDIDATE','FALLBACK_REUSE','REJECTED'))]
        report=audit.cycle_summary(rows)
        self.assertEqual(report['cycles'],3);self.assertEqual(report['deadline_misses'],1)
        self.assertAlmostEqual(report['verified_cycle_ratio'],2/3)
        self.assertIsNone(report['verified_short_segment_ratio'])
        self.assertAlmostEqual(report['fresh_plan_ratio'],1/3)
        self.assertEqual(report['conflict_new_successes'],1)

    def test_gaps_are_counted_in_temporal_coverage(self):
        rows=[dict(execution_start=t,status='DYNAMIC_CANDIDATE') for t in (10.,10.2)]
        self.assertAlmostEqual(audit.temporal_coverage(rows),2/3)

    def test_export_without_commands_never_claims_px4_or_performance_pass(self):
        rows=[dict(event='cycle',wall_start=1.+i*.1,cycle_ms=10.,submit_ms=8.,stamp=10+i*.1,
                   status='UNCHANGED_CANDIDATE',reason='clear') for i in range(3)]
        class Bag:
            def __init__(self,*args):pass
            def __enter__(self):return self
            def __exit__(self,*args):pass
            def read_messages(self,**kwargs):
                return iter(('/ego_shadow/dynamic_candidate_refiner/submission_events',types.SimpleNamespace(data=json.dumps(r)),
                             types.SimpleNamespace(to_sec=lambda:10.)) for r in rows)
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);(root/'scene_0.bag').touch()
            with patch.dict(sys.modules,rosbag=types.SimpleNamespace(Bag=Bag)),patch.object(sys,'argv',['audit','--directory',directory,'--warmup','0']),patch('builtins.print'):
                audit.main()
            report=json.loads((root/'rolling_report.json').read_text())
            self.assertEqual(report['timing']['cycles'],3)
            self.assertEqual(report['timing']['performance_verdict'],'NOT_PASSED')
            self.assertEqual(report['executor_samples'],0)
            self.assertFalse(report['goal_reached_observed'])
            self.assertEqual(len((root/'submission_events.jsonl').read_text().splitlines()),3)


if __name__=='__main__':unittest.main()
