"""The carrier's velocity and heading, estimated from the camera alone.

Nothing about the carrier's motion is received. Its beacon gives a position fix, used
only to fly to it; from the first marker on, everything comes from the pixel error:

    v_c  = v_drone + de/dt      e: marker-derived offset to the aim point, NED metres
    psi_c                       the marker's orientation on the deck, through the attitude

The rate is taken between consecutive detections of the SAME marker and first-order
filtered with tau_v; a switch of marker, or a gap longer than hold_s, restarts the
difference without restarting the estimate. When the vehicle tracks perfectly, e and
its rate are zero and v_c equals the drone's own EKF velocity, as it should. The last
estimate persists through a dropout - the feedforward is what flies the vehicle while
vision is away. robust=True (FF=gated) adds two guards: a rate faster than v_max is a
transient and is not filtered in, and across a gap the carrier velocity is kept rather
than the old rate, so the estimate does not resume as the new drone velocity plus a rate
measured against the old one.
"""
import math
import numpy as np


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Carrier:
    def __init__(self, tau_v, hold_s, robust=False, v_max=1.5):
        self.tau_v, self.hold_s, self.robust, self.v_max = tau_v, hold_s, robust, v_max
        self.t, self.e, self.marker = None, None, None
        self.de, self.v, self.psi = np.zeros(2), np.zeros(2), None

    def update(self, t, e, v_drone, psi, marker):
        """A new detection at time t: offset e (NED, m), the drone's EKF velocity, deck heading."""
        e = np.asarray(e, float); v_drone = np.asarray(v_drone, float)[:2]
        a = 1.0
        if self.t is not None and marker == self.marker and 0 < t - self.t <= self.hold_s:
            dt = t - self.t
            a = dt / (self.tau_v + dt)
            rate = (e - self.e) / dt
            if not (self.robust and np.linalg.norm(rate) > self.v_max):
                self.de += a * (rate - self.de)
        elif self.robust and self.t is not None:
            self.de = self.v - v_drone
        self.t, self.e, self.marker = t, e, marker
        self.v = v_drone + self.de
        self.psi = psi if self.psi is None else _wrap(self.psi + a * _wrap(psi - self.psi))
        return self.state(t)

    def state(self, t):
        """(v_north, v_east, heading, 0.0) - the shape the law and the lever arms expect; None before the first marker."""
        if self.t is None:
            return None
        return (float(self.v[0]), float(self.v[1]), float(self.psi), 0.0)

    def age(self, t):
        return float('inf') if self.t is None else t - self.t


class Fix:
    """Velocity of the beacon fix, by differencing the fix stream - for the approach only, so the
    vehicle flies WITH the carrier instead of a lag behind it. Still nothing received but positions."""
    def __init__(self, tau):
        self.tau, self.last, self.v = tau, None, np.zeros(2)

    def update(self, t, n, e):
        if self.last is not None and self.last[0] != t:
            if 0 < t - self.last[0] <= 1.0:
                dt = t - self.last[0]; a = dt / (self.tau + dt)
                self.v += a * ((np.array([n, e]) - self.last[1:]) / dt - self.v)
            else:
                self.v = np.zeros(2)
        if self.last is None or self.last[0] != t:
            self.last = np.array([t, n, e])
        return self.v
