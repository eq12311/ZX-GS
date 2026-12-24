"""Pair matching for live hooks, plus the historical upper-hook replay rules."""
import numpy as np

from UpperHook import select_consistent, validate_options


class HookFramePairs:
    """Pair two independently measured D/E results in camera coordinates."""
    tolerance_mm = 5.
    fallback_min_frames = 3

    def __init__(self):
        self.valid_frames = []
        self.previous = None
        self.initial_pair = None

    def update(self, points, snapshot):
        if points is None:
            self.previous = None
            return None

        current = (np.asarray(points, dtype=float), snapshot['sequence'])
        if current[0].shape != (2, 5) or not np.isfinite(current[0]).all():
            self.previous = None
            return None
        adjacent = self.previous
        previous_count = len(self.valid_frames)
        self.previous = current
        self.valid_frames.append(current)
        if adjacent is not None and self._error(adjacent, current)[0] <= self.tolerance_mm:
            return self._average(adjacent, current, snapshot, 'consecutive_pair')
        if previous_count == 1:
            first = self.valid_frames[0]
            if self._error(first, current)[0] <= self.tolerance_mm:
                self.initial_pair = (first, current, snapshot)
        elif previous_count >= self.fallback_min_frames-1:
            first = min(self.valid_frames[:-1], key=lambda frame: self._error(frame, current))
            if self.initial_pair is not None:
                early_a, early_b, early_snapshot = self.initial_pair
                self.initial_pair = None
                if self._error(early_a, early_b) < self._error(first, current):
                    return self._average(early_a, early_b, early_snapshot, 'accumulated_pair')
            if self._error(first, current)[0] <= self.tolerance_mm:
                return self._average(first, current, snapshot, 'accumulated_pair')
        return None

    @staticmethod
    def _error(first, second):
        delta = np.abs(first[0][:, 2:] - second[0][:, 2:])
        return float(delta.max()), float(delta.sum())

    @staticmethod
    def _average(first, second, snapshot, rule):
        points = ((first[0] + second[0]) / 2).tolist()
        return points, snapshot, rule, [first[1], second[1]]


class UpperHookVotes:
    """Previous voting behavior used by saved December replay comparisons."""
    def __init__(self, options=None):
        self.config = validate_options(options)
        self.mid_y = sum(self.config['roi'][1::2]) / 2
        self.votes = []
        self.anchor = self.pending = self.last_valid = None
        self.missing = self.resets = 0
        self.unstable = False

    def _reset(self):
        self.resets += int(self.anchor is not None)
        self.votes.clear()
        self.anchor = self.pending = self.last_valid = None
        self.missing = 0

    def _identity(self, result):
        (x0, y0, z0), (x1, y1, z1) = result['endpoints']
        slope = (x1-x0)/(y1-y0)
        fraction = (self.mid_y-y0)/(y1-y0)
        return np.array([x0+slope*(self.mid_y-y0), slope, z0+(z1-z0)*fraction])

    @staticmethod
    def _same(a, b):
        return bool(np.all(np.abs(a-b) <= [6, .035, 6]))

    def update(self, result, snapshot, now):
        self.votes = [vote for vote in self.votes if now-vote[2] <= 2.]
        event = 'matched'
        if self.last_valid is not None and now-self.last_valid > 1.25:
            self._reset()
            event = 'evidence_timeout'
        if not result['success']:
            self.pending = None
            reason = result['reason']
            if reason in ('ambiguous_candidates', 'target_outside_roi', 'invalid_depth',
                          'invalid_roi', 'invalid_rgb_shape', 'lamp_interference'):
                self._reset()
                return None, 'target_evidence_invalid'
            if reason == 'rgb_depth_disagreement':
                self.missing = 0
                return None, 'rgb_veto'
            self.missing += 1
            if self.missing >= 2:
                self._reset()
                return None, 'consecutive_missing'
            return None, 'missing'

        self.missing = 0
        identity = self._identity(result)
        vote = (result, snapshot, now)
        if self.anchor is None:
            self.anchor = identity
        elif not self._same(identity, self.anchor):
            self.unstable = True
            if self.pending is None or not self._same(identity, self._identity(self.pending[0])):
                self.pending = vote
                return None, 'pending_target_change'
            previous = self.pending
            self._reset()
            self.anchor = self._identity(previous[0])
            self.votes.append(previous)
            event = 'target_changed'
        self.pending = None
        self.last_valid = now
        self.votes.append(vote)
        selected = select_consistent([entry[0] for entry in self.votes], self.config)
        if selected is not None:
            best, best_snapshot, _ = self.votes[selected]
            delta = np.abs(np.asarray(best['endpoints'])-result['endpoints'])
            if (delta[:,:2].max() <= self.config['consensus_px']
                    and delta[:,2].max() <= self.config['consensus_mm']):
                return (best, best_snapshot), event
        return None, event
