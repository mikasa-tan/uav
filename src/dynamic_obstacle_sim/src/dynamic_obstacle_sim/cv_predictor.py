"""Causal windowed constant-velocity baseline; no ground-truth or motion labels."""
from collections import deque
import math

import numpy as np


class CVPredictor:
    def __init__(self, frame='map', history_seconds=.5, min_samples=3,
                 min_span=.1, max_age=.2, max_samples=50, horizon=3.):
        values = (history_seconds, min_span, max_age, horizon)
        if (not frame or not all(math.isfinite(v) and v > 0 for v in values)
                or min_span > history_seconds or not isinstance(min_samples, int)
                or not isinstance(max_samples, int) or not 2 <= min_samples <= max_samples):
            raise ValueError('Invalid predictor configuration')
        self.frame, self.window, self.min_samples = frame, history_seconds, min_samples
        self.min_span, self.max_age, self.max_samples, self.horizon = min_span, max_age, max_samples, horizon
        self.tracks = {}
        self.last_now = self.stamp = self.session = self.index = None
        self.status = 'no_input'

    def _clock(self, now):
        if not math.isfinite(now) or now <= 0:
            raise ValueError('Require a positive finite ROS time')
        if self.last_now is not None and now < self.last_now:
            self.tracks.clear()
            self.stamp = self.session = self.index = None
            self.status = 'clock_reset'
        self.last_now = now

    def invalidate(self):
        self.tracks.clear()
        self.status = 'invalid_input'

    def update(self, stamp, frame, episode, seed, index, obstacles, now):
        """Each input is a complete snapshot. Missing IDs disappear immediately."""
        try:
            self._clock(now)
            if (frame != self.frame or not math.isfinite(stamp) or stamp <= 0
                    or not -.01 <= now-stamp <= self.max_age+1e-9
                    or (self.stamp is not None and stamp <= self.stamp)):
                raise ValueError('Wrong frame, stale/future or nonincreasing observation time')
            if any(not isinstance(v, int) or not 0 <= v <= 0xffffffff for v in (episode, seed, index)):
                raise ValueError('Invalid session/sample identity')
            checked = {}
            for o in obstacles:
                oid = o['id']
                if not isinstance(oid, int) or not 0 <= oid <= 0xffffffff or oid in checked:
                    raise ValueError('Invalid or duplicate obstacle ID')
                p, v, size = [np.asarray(o[n], dtype=float) for n in ('position', 'velocity', 'size')]
                radius = 0.  # Legacy wire field; predictions use full world-AABB size.
                if (any(a.shape != (3,) or not np.isfinite(a).all() for a in (p, v, size))
                        or np.any(size <= 0)
                        or not isinstance(o['model_name'], str) or not o['model_name']):
                    raise ValueError('Invalid obstacle state or geometry')
                checked[oid] = (p.copy(), v.copy(), tuple(size), radius, o['model_name'])
            session = (episode, seed)
            if (self.session != session or (self.index is not None and index <= self.index)
                    or (self.stamp is not None and stamp-self.stamp > self.max_age+1e-9)):
                self.tracks.clear()
            new_tracks = {}
            for oid, (p, v, size, radius, name) in checked.items():
                geometry = (name, size, radius)
                old = self.tracks.get(oid)
                history = old[1] if old and old[0] == geometry else deque(maxlen=self.max_samples)
                history.append((stamp, p, v))
                while history and stamp-history[0][0] > self.window+1e-9:
                    history.popleft()
                new_tracks[oid] = (geometry, history)
            self.tracks = new_tracks
            self.stamp, self.session, self.index = stamp, session, index
            self.status = 'observed'
        except (ValueError, KeyError, TypeError, OverflowError):
            self.invalidate()
            raise

    def predict(self, now, offsets):
        """Offsets are seconds after query time, not after the last observation."""
        self._clock(now)
        offsets = np.asarray(offsets, dtype=float)
        if (offsets.ndim != 1 or not offsets.size or not np.isfinite(offsets).all()
                or offsets[0] < 0 or offsets[-1] > self.horizon+1e-9 or np.any(np.diff(offsets) <= 0)):
            raise ValueError('Offsets must be increasing within the configured horizon')
        result = {'query_time': now, 'offsets': offsets.copy(), 'valid': False,
                  'status': self.status, 'obstacles': [], 'session': self.session, 'index': self.index}
        if self.stamp is None or self.status != 'observed':
            return result
        if now-self.stamp > self.max_age+1e-9:
            self.tracks.clear()
            self.status = result['status'] = 'stale'
            return result
        if now < self.stamp:
            result['status'] = 'future_input'
            return result
        if not self.tracks:
            result.update(valid=True, status='empty')
            return result
        for oid, (geometry, history) in sorted(self.tracks.items()):
            if len(history) < self.min_samples or history[-1][0]-history[0][0] < self.min_span-1e-9:
                result.update(status='warming_up', obstacles=[])
                return result
            times = np.array([h[0] for h in history])
            positions = np.array([h[1] for h in history])
            velocity = np.mean([h[2] for h in history], axis=0)
            # Align every position sample to the newest observation before averaging.
            position = np.mean(positions+(self.stamp-times)[:, None]*velocity, axis=0)
            predicted = position+(now+offsets-self.stamp)[:, None]*velocity
            if not np.isfinite(predicted).all():
                self.invalidate()
                result.update(status='invalid_input', obstacles=[])
                return result
            name, size, radius = geometry
            result['obstacles'].append(dict(id=oid, model_name=name, size=size, radius=radius,
                observation_time=self.stamp, history_count=len(history), history_span=times[-1]-times[0],
                position=position, velocity=velocity, positions=predicted))
        result.update(valid=True, status='ready')
        return result
