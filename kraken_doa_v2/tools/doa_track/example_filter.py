"""A filter of your own for filter_bench.py (--filter example_filter.py): copy
this file and change it. It needs a class Filter with update() and predict();
reset() is optional (called when the VFO was retuned).

This one is an alpha-beta filter, as a plain example of the interface.
"""


class Filter:
    ALPHA, BETA, GATE, LOST_S = 0.35, 0.05, 3.0, 5.0

    def __init__(self):
        self.reset()

    def reset(self):
        self.t = None
        self.az = self.rate = 0.0

    def update(self, f):
        """One MUSIC frame, in time order. f: ts_ms, az_deg (None = no peak),
        ratio, confidence, power_db, freq_hz, num_elements, cov (the
        covariance's bytes: complex64, M x M) ... - the `frames` columns."""
        if f['az_deg'] is None or f['ratio'] < self.GATE:
            return
        if self.t is None or f['ts_ms'] - self.t > self.LOST_S * 1000:
            self.t, self.az, self.rate = f['ts_ms'], f['az_deg'], 0.0
            return
        dt = (f['ts_ms'] - self.t) / 1000.0
        if dt <= 0:
            return
        pred = self.az + self.rate * dt
        err = (f['az_deg'] - pred + 180.0) % 360.0 - 180.0
        self.az = (pred + self.ALPHA * err) % 360.0
        self.rate += self.BETA * err / dt
        self.t = f['ts_ms']

    def predict(self, t_ms):
        """The bearing at t_ms (MUSIC azimuth, counter-clockwise), or None."""
        if self.t is None:
            return None
        return self.az + self.rate * min((t_ms - self.t) / 1000.0, 1.0)
