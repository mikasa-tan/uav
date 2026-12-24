"""Unit tests for unactivated first-slot phase-lag re-anchoring and SITL disk preflight."""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from dynamic_obstacle_sim.execution_slot import SlotTracker

ROOT = Path(__file__).resolve().parents[3]
if str(ROOT / 'tools') not in sys.path:
    sys.path.insert(0, str(ROOT / 'tools'))
import sitl  # noqa: E402


class FirstSlotReanchorTests(unittest.TestCase):
    def test_single_late_first_release_still_rejects(self):
        tracker = SlotTracker(period=0.1, min_lead=0.02)
        with self.assertRaisesRegex(ValueError, 'first_slot_release_too_late'):
            tracker.target(64.09, scheduled_release=64.0)
        self.assertIsNone(tracker.last_committed)

    def test_persistent_subperiod_phase_lag_recovers_on_second_tick(self):
        tracker = SlotTracker(period=0.1, min_lead=0.02)
        # Simulate Run 2 desktop timing: timer fires every 0.1 s (queue_delay=0),
        # but current_expected stays 0.09 s behind now on consecutive ticks.
        with self.assertRaisesRegex(ValueError, 'first_slot_release_too_late'):
            tracker.target(73.073, scheduled_release=72.983)
        slot = tracker.target(73.173, scheduled_release=73.083)
        self.assertEqual(slot.reason, 'first_slot_reanchored')
        self.assertFalse(slot.continuous)
        self.assertGreaterEqual(slot.lead_time, tracker.min_lead)
        self.assertAlmostEqual(slot.start, 73.273)
        tracker.commit(slot.start)
        nxt = tracker.target(73.273, scheduled_release=73.183)
        self.assertTrue(nxt.continuous)
        self.assertAlmostEqual(nxt.start, 73.373)

    def test_full_period_stale_scheduled_release_reanchors_with_min_lead(self):
        tracker = SlotTracker(period=0.1, min_lead=0.02)
        slot = tracker.target(73.073, scheduled_release=72.973)
        self.assertEqual(slot.reason, 'first_slot_reanchored')
        self.assertGreaterEqual(slot.lead_time, tracker.min_lead)
        self.assertAlmostEqual(slot.start, 73.173)

    def test_full_period_stale_but_still_exhausted_still_rejects(self):
        tracker = SlotTracker(period=0.1, min_lead=0.02)
        # Even after shifting by 10 full periods, 0.09 s lag leaves only 0.01 s < min_lead.
        with self.assertRaisesRegex(ValueError, 'first_slot_release_too_late'):
            tracker.target(73.09, scheduled_release=72.00)
        self.assertIsNone(tracker.last_committed)

    def test_active_chain_lag_still_strictly_rejects(self):
        tracker = SlotTracker(period=0.1, max_lateness=0.05, min_lead=0.02)
        tracker.commit(73.173)
        with self.assertRaisesRegex(ValueError, 'execution_slot_backpressure'):
            tracker.target(73.35, scheduled_release=73.173)
        # Valid active chain boundary stays strictly continuous and unretimed.
        cont = tracker.target(73.29, scheduled_release=73.173)
        self.assertTrue(cont.continuous)
        self.assertAlmostEqual(cont.start, 73.273)

    def test_future_scheduled_release_still_rejects(self):
        tracker = SlotTracker(period=0.1, min_lead=0.02)
        with self.assertRaisesRegex(ValueError, 'invalid_scheduled_release'):
            tracker.target(73.0, scheduled_release=73.05)


class SitlDiskPreflightTests(unittest.TestCase):
    def test_low_disk_space_blocks_host_check(self):
        low = SimpleNamespace(total=100 * 1024 ** 3, used=99 * 1024 ** 3, free=994 * 1024 ** 2)
        with patch.object(sitl.shutil, 'disk_usage', return_value=low):
            issues = sitl.inspect_host()
        self.assertTrue(any('insufficient disk space' in item for item in issues), issues)

    def test_sufficient_disk_space_passes_disk_check(self):
        ok = SimpleNamespace(total=100 * 1024 ** 3, used=80 * 1024 ** 3, free=19 * 1024 ** 3)
        with patch.object(sitl.shutil, 'disk_usage', return_value=ok):
            issues = sitl.inspect_host()
        self.assertFalse(any('insufficient disk space' in item for item in issues), issues)


if __name__ == '__main__':
    unittest.main()
