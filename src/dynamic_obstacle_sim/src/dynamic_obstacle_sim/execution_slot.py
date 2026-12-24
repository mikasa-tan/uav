"""Continuous, absolute execution slots.

The historical rule ``max(now + lead, committed_start + 0.1)`` only made
starts monotone.  When the planner released late it silently moved the next
start forward and left a permit gap: with ``now=222.274`` and
``committed_start=222.183`` the next permit started at ``222.374`` while the
active permit ended at ``222.283`` (91 ms uncovered).

A slot chain is continuous only when every next start equals the previous
committed slot end.  This module makes that rule explicit, distinguishes a
late release from a retimed curve, and exposes a small tracker used by the
planner and its regression tests.  Nothing here ever rewrites an absolute
start time to make a late curve look timely.
"""
import math

SLOT_PERIOD = 0.1
DEFAULT_MAX_LATENESS = 0.05
DEFAULT_MIN_LEAD = 0.02


def _finite(*values):
    return all(isinstance(v, (int, float)) and math.isfinite(v) for v in values)


def execution_slot(now, lead, committed_start=None, max_lead=0.2,
                   period=None, max_lateness=DEFAULT_MAX_LATENESS):
    """Return the next absolute slot start.

    With a committed slot the only continuous answer is
    ``committed_start + period``.  It is never retimed to ``now + lead``.
    Without one the first slot is ``now + lead``.

    Raises ``execution_slot_backpressure`` when the continuous boundary is
    already too far in the past to hand over safely, or absurdly far ahead.
    """
    period = lead if period is None else float(period)
    if not _finite(now, lead, max_lead, period) or lead <= 0 or period <= 0:
        raise ValueError('invalid_execution_slot_clock')
    if committed_start is None:
        return now + lead
    if not _finite(committed_start):
        raise ValueError('invalid_committed_slot')
    start = committed_start + period
    if start < now - max_lateness:
        raise ValueError('execution_slot_backpressure')
    if start > now + max(max_lead, 2.0 * period) + 1e-9:
        raise ValueError('execution_slot_backpressure')
    return start


def slot_continuous(previous_start, start, period=SLOT_PERIOD, tol=1e-6):
    """True when ``start`` is the exact end of the previous slot."""
    return abs((start - previous_start) - period) <= tol


class SlotTarget(object):
    __slots__ = ('start', 'end', 'lead_time', 'continuous', 'reason')

    def __init__(self, start, end, lead_time, continuous, reason):
        self.start, self.end = float(start), float(end)
        self.lead_time, self.continuous, self.reason = float(lead_time), bool(continuous), reason

    def as_dict(self):
        return dict(start=self.start, end=self.end, lead_time=self.lead_time,
                    continuous=self.continuous, reason=self.reason)


class SlotTracker(object):
    """Auditable fixed-period slot chain for one planner session.

    ``active_start`` (from the executor-confirmed active trajectory) wins over
    the locally remembered start, so an executor restart cannot silently
    re-anchor the chain.  ``reset`` must only be called on a declared safe
    gap, a clock reset or an executor/session change.
    """

    def __init__(self, period=SLOT_PERIOD, max_lateness=DEFAULT_MAX_LATENESS,
                 min_lead=DEFAULT_MIN_LEAD):
        if not _finite(period, max_lateness, min_lead) or period <= 0 or min_lead < 0:
            raise ValueError('invalid_slot_tracker_configuration')
        self.period, self.max_lateness, self.min_lead = float(period), float(max_lateness), float(min_lead)
        self.last_start = None
        self.last_committed = None
        self.resets = 0
        self.breaks = []
        self._first_late_now = None

    def reset(self, reason='reset'):
        self.last_start = None
        self.last_committed = None
        self._first_late_now = None
        self.resets += 1
        self.breaks.append(reason)

    def target(self, now, active_start=None, lead=None, scheduled_release=None):
        """Return the next ``SlotTarget``.

        A continuous target exists when either the executor-confirmed active
        slot or the locally committed slot is known.  Its lead time may be
        smaller than ``lead``; the caller must then use a pre-certified
        continuation/backup instead of a fresh full-horizon solve.
        """
        lead = self.period if lead is None else float(lead)
        if not _finite(now, lead) or lead <= 0:
            raise ValueError('invalid_execution_slot_clock')
        # The newer of the executor-confirmed and locally committed start wins;
        # an executor that is one message behind must not move the chain back.
        previous = self.last_start
        if active_start is not None and (previous is None or active_start > previous):
            previous = active_start
        if previous is None:
            # A delayed first callback must not shift the entire chain past
            # the next scheduled release. Bind before constructing any curve.
            release = now if scheduled_release is None else scheduled_release
            if not _finite(release) or release > now + 1e-9:
                raise ValueError('invalid_scheduled_release')
            reanchored = False
            if scheduled_release is not None and now - release >= self.period - 1e-9:
                # Re-anchor stale unactivated timer phase lagging by >= 1 full period.
                missed = int(math.floor((now - release + 1e-9) / self.period))
                release = release + missed * self.period
                reanchored = True
            start = release + lead
            if scheduled_release is not None and start - now < self.min_lead:
                # If an unactivated timer keeps firing with a persistent phase lag
                # (queue_delay_ms=0 while current_expected lags now), re-anchor to
                # the next legal first slot instead of deadlocking forever.
                if (self._first_late_now is not None
                        and now - self._first_late_now >= 0.5 * self.period):
                    start = now + lead
                    self._first_late_now = None
                    return SlotTarget(start, start + self.period, start - now, False, 'first_slot_reanchored')
                self._first_late_now = float(now)
                raise ValueError('first_slot_release_too_late')
            self._first_late_now = None
            return SlotTarget(start, start + self.period, start - now, False,
                              'first_slot_reanchored' if reanchored else 'first_slot')
        self._first_late_now = None
        if not _finite(previous):
            raise ValueError('invalid_committed_slot')
        # The continuous chain stays anchored even if this attempt is rejected.
        self.last_start = float(previous)
        start = previous + self.period
        if start < now - self.max_lateness:
            raise ValueError('execution_slot_backpressure')
        if start > now + max(self.period, lead) + self.period + 1e-9:
            raise ValueError('execution_slot_backpressure')
        continuous = True
        return SlotTarget(start, start + self.period, start - now, continuous, 'continuous')

    def commit(self, start):
        if not _finite(start):
            raise ValueError('invalid_slot_start')
        if self.last_start is not None and not slot_continuous(self.last_start, start, self.period):
            raise ValueError('non_continuous_slot_commit')
        self.last_start = float(start)
        self.last_committed = float(start)
