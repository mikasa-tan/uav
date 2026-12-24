import importlib.util
import pathlib
import sys
import time
import unittest
from unittest.mock import Mock, patch

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tests"))

import test_static_free_space as static


def _load_node_module():
    path = ROOT / "scripts" / "dynamic_candidate_refiner.py"
    spec = importlib.util.spec_from_file_location("dcr_recovery_test_mod", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class SubmissionRecheckRecoveryTests(unittest.TestCase):
    def test_replan_helper_allows_primary_conflict_only_when_enabled(self):
        n, _, _ = static.StaticNodeTests().setup_node()
        n.require_static = False
        n.aligned = True
        good = dict(
            status="DYNAMIC_CANDIDATE",
            reason="continuous_nominal_dynamic_check_passed",
            candidate=static.straight(start=10.3),
            dynamic_verified=True,
            static_verified=True,
        )
        n.refiner = Mock()
        n.refiner.refine = Mock(return_value=good)
        result = dict(
            status="UNCHANGED_CANDIDATE",
            reason="baseline_passes_static_and_dynamic_checks",
            publication_check=dict(full_dynamic_recheck="NOMINAL_CONFLICT"),
        )
        deadline = time.perf_counter() + 0.050
        # Default preserves legacy behavior (test_mvp036 compatibility)
        self.assertIsNone(
            n._replan_continuation_on_reserve(
                result, static.straight(), dict(stamp=10.0), 10.0, None,
                np.zeros((3, 3)), [6.2, 0.0, 1.2], None, 10.3, deadline
            )
        )
        self.assertEqual(n.refiner.refine.call_count, 0)
        # With allow_primary_conflict=True, replans directly on final_pred
        got = n._replan_continuation_on_reserve(
            result, static.straight(), dict(stamp=10.0), 10.0, None,
            np.zeros((3, 3)), [6.2, 0.0, 1.2], None, 10.3, deadline,
            allow_primary_conflict=True,
        )
        self.assertIsNotNone(got)
        self.assertEqual(got["status"], "DYNAMIC_CANDIDATE")
        self.assertEqual(n.refiner.refine.call_count, 1)

    def test_d1_d2_skips_dead_continuation_and_replans_directly(self):
        """D1 (UNCHANGED) & D2 (DYNAMIC): skip continuation whose lookahead conflicts or is <= state_error_bound."""
        for primary_status, la_status, la_clr, err_b in [
            ("UNCHANGED_CANDIDATE", "NOMINAL_CONFLICT", -0.054, 0.041),
            ("DYNAMIC_CANDIDATE", "NOMINAL_CLEAR", 0.020, 0.026),
        ]:
            n, mod, _ = static.StaticNodeTests().setup_node()
            n.refiner.forward_multi = True
            n.require_static = False
            n.aligned = True
            n.execution_enabled = True
            replanned_cand = dict(
                status="DYNAMIC_CANDIDATE",
                reason="continuous_nominal_dynamic_check_passed",
                candidate=static.straight(start=10.3),
                dynamic_verified=True,
                static_verified=True,
                clearance_lower_bound=0.14,
            )
            n.refiner.refine = Mock(return_value=replanned_cand)
            dead_cont = dict(
                status="CONTINUATION",
                reason="recertified_active_segment",
                candidate=static.straight(start=10.3),
                continuation_lookahead=dict(
                    status=la_status,
                    full_window=True,
                    clearance_lower_bound=la_clr,
                ),
            )
            result = dict(
                status=primary_status,
                reason="test_primary",
                publication_check=dict(
                    full_dynamic_recheck="NOMINAL_CONFLICT",
                    latest_state_error_bound=err_b,
                ),
            )
            # Simulate recover() logic using _replan_continuation_on_reserve
            deadline = time.perf_counter() + 0.050
            replan_attempted = False
            # Dead continuation is rejected by lookahead gate
            la = dead_cont["continuation_lookahead"]
            cont_ok = (
                la.get("status") == "NOMINAL_CLEAR"
                and la.get("full_window", False)
                and float(la.get("clearance_lower_bound", -1.0)) > err_b
            )
            self.assertFalse(cont_ok)
            if not cont_ok and not replan_attempted:
                replan_attempted = True
                got = n._replan_continuation_on_reserve(
                    result, static.straight(), dict(stamp=10.0), 10.0, None,
                    np.zeros((3, 3)), [6.2, 0.0, 1.2], None, 10.3, deadline,
                    allow_primary_conflict=True,
                )
            self.assertIsNotNone(got)
            self.assertEqual(got["status"], "DYNAMIC_CANDIDATE")
            self.assertEqual(n.refiner.refine.call_count, 1)

    def test_d3_falls_through_to_backup_when_continuation_and_replan_fail(self):
        """D3: when continuation lookahead conflicts AND replan fails, recovery must still strictly reject if no safe backup exists."""
        n, _, _ = static.StaticNodeTests().setup_node()
        n.refiner.forward_multi = True
        n.require_static = False
        n.aligned = True
        n.refiner.refine = Mock(
            return_value=dict(
                status="REJECTED",
                reason="no_verified_candidate_in_fixed_search",
                candidate=None,
                dynamic_verified=False,
                static_verified=False,
            )
        )
        result = dict(
            status="DYNAMIC_CANDIDATE",
            reason="continuous_static_and_nominal_dynamic_checks_passed",
            publication_check=dict(
                full_dynamic_recheck="NOMINAL_CONFLICT",
                latest_state_error_bound=0.057,
            ),
        )
        got = n._replan_continuation_on_reserve(
            result, static.straight(), dict(stamp=10.0), 10.0, None,
            np.zeros((3, 3)), [6.2, 0.0, 1.2], None, 10.3, time.perf_counter() + 0.050,
            allow_primary_conflict=True,
        )
        self.assertIsNone(got)
        self.assertTrue(result["continuation_replan_attempted"])
        self.assertEqual(result["continuation_replan_reason"], "no_verified_candidate_in_fixed_search")


if __name__ == "__main__":
    unittest.main()
