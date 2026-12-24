"""Continuous execution slots: the historical permit gap must stay closed."""
import unittest

from dynamic_obstacle_sim.execution_slot import (
    SlotTracker, execution_slot, slot_continuous)


class SlotContinuityRegression(unittest.TestCase):
    def test_first_slot_after_late_startup_uses_expected_release(self):
        tracker=SlotTracker()
        # T3_run02. The next tick at 64.100 cannot acknowledge 64.128.
        first=tracker.target(64.028,scheduled_release=64.)
        self.assertAlmostEqual(first.start,64.1)
        self.assertAlmostEqual(first.lead_time,.072)
        tracker.commit(first.start)
        self.assertAlmostEqual(tracker.target(64.101,scheduled_release=64.1).start,64.2)
        self.assertAlmostEqual(tracker.target(64.149,scheduled_release=64.1).start,64.2)

    def test_exhausted_first_release_cannot_be_retimed(self):
        tracker=SlotTracker()
        with self.assertRaisesRegex(ValueError,'first_slot_release_too_late'):
            tracker.target(64.09,scheduled_release=64.)
        with self.assertRaisesRegex(ValueError,'invalid_scheduled_release'):
            tracker.target(63.99,scheduled_release=64.)
        self.assertIsNone(tracker.last_committed)

    def test_historical_91_ms_gap_is_closed(self):
        # Historical failure: the tick ran at 222.274, the active slot started
        # at 222.183, but max(now+lead, committed+period)=222.374 left 91 ms of
        # the active lease (until 222.283) uncovered.
        active_start = 222.183
        active_end = 222.283
        next_start = execution_slot(222.274, .1, active_start)
        self.assertAlmostEqual(next_start, active_end)
        self.assertAlmostEqual(next_start - active_end, 0.)
        self.assertTrue(slot_continuous(active_start, next_start))

    def test_late_release_never_retimes_the_slot(self):
        tracker = SlotTracker(period=.1)
        first = tracker.target(10.)
        self.assertAlmostEqual(first.start, 10.1)  # First slot keeps the lead.
        tracker.commit(first.start)
        # Planner returns 70 ms late; the target is still the exact boundary.
        target = tracker.target(10.165)
        self.assertAlmostEqual(target.start, 10.2)
        self.assertTrue(target.continuous)
        self.assertAlmostEqual(target.lead_time, .035)

    def test_executor_confirmed_start_wins_and_reset_is_explicit(self):
        tracker = SlotTracker(period=.1)
        tracker.commit(10.1)
        # A newer executor acknowledgement moves the chain forward.
        target = tracker.target(10.21, active_start=10.2)
        self.assertAlmostEqual(target.start, 10.3)
        # An older executor message must not move it back.
        target = tracker.target(10.21, active_start=10.0)
        self.assertAlmostEqual(target.start, 10.3)
        tracker.reset('executor_restarted')
        self.assertEqual(tracker.resets, 1)
        self.assertAlmostEqual(tracker.target(10.3).start, 10.4)

    def test_too_late_boundary_is_explicit_backpressure(self):
        tracker = SlotTracker(period=.1, max_lateness=.05)
        tracker.commit(10.1)
        with self.assertRaisesRegex(ValueError, 'execution_slot_backpressure'):
            tracker.target(10.26)
        # Exactly at the lateness limit is still admissible.
        self.assertAlmostEqual(tracker.target(10.25).start, 10.2)

    def test_non_continuous_commit_is_rejected(self):
        tracker = SlotTracker(period=.1)
        tracker.commit(10.1)
        with self.assertRaisesRegex(ValueError, 'non_continuous_slot_commit'):
            tracker.commit(10.25)

    def test_legacy_execution_slot_returns_first_slot_then_continuous(self):
        self.assertAlmostEqual(execution_slot(10., .1), 10.1)
        self.assertAlmostEqual(execution_slot(10.05, .1, 10.1), 10.2)
        with self.assertRaisesRegex(ValueError, 'invalid_execution_slot_clock'):
            execution_slot(float('nan'), .1)


if __name__ == '__main__':
    unittest.main()
