"""Streaming first-approach metrics from synchronized relative state."""
import math


class FirstApproach:
    def __init__(self, post_seconds=2.):
        self.post_seconds = post_seconds
        self.previous = None
        self.crossing_ns = None
        self.minimum = None
        self.interpolated = None
        self.segment = None
        self.samples = 0
        self.maximum_gap_s = 0.

    def update(self, stamp, position, velocity, segment):
        if not all(math.isfinite(v) for v in (*position, *velocity)):
            raise ValueError('invalid synchronous truth')
        if self.segment is not None and segment != self.segment:
            raise ValueError('truth segment changed')
        self.segment = segment
        distance = math.hypot(*position)
        closing = -sum(p*v for p, v in zip(position, velocity))/distance if distance else 0.
        lateral = math.sqrt(max(0., sum(v*v for v in velocity)-closing**2))
        record = dict(stamp_ns=stamp, range_m=distance, lateral_relative_speed_m_s=lateral)
        if self.previous and stamp <= self.previous[0]:
            return False
        self.samples += 1
        if self.previous:
            self.maximum_gap_s = max(self.maximum_gap_s, (stamp-self.previous[0])/1e9)
        if self.crossing_ns is None:
            if self.minimum is None or distance < self.minimum['range_m']:
                self.minimum = record
            if self.previous and self.previous[3] > 0 and closing <= 0:
                before, r0, _, _ = self.previous
                # Closest point on the sampled relative-position chord, not a flight model.
                delta = [b-a for a, b in zip(r0, position)]
                norm = sum(d*d for d in delta)
                fraction = max(0., min(1., -sum(a*d for a, d in zip(r0, delta))/norm)) if norm else 0.
                self.interpolated = dict(stamp_ns=round(before+fraction*(stamp-before)),
                    range_m=math.hypot(*(a+fraction*d for a, d in zip(r0, delta))),
                    estimator='linear_relative_position_chord')
                self.crossing_ns = stamp
        self.previous = stamp, tuple(position), tuple(velocity), closing
        return self.crossing_ns is not None and (stamp-self.crossing_ns)/1e9 >= self.post_seconds

    def result(self):
        return dict(sampled_minimum=self.minimum, interpolated_minimum=self.interpolated,
                    crossing_ns=self.crossing_ns, samples=self.samples, maximum_gap_s=self.maximum_gap_s)
