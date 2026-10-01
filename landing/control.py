"""The control law. This file is the thesis; everything else is plumbing.

    u = v_c + k * e           horizontal, NED
    v_z = descent rate        once tracking has settled; loop open below cutoff

e is the NED vector from the vehicle to the marker, v_c the carrier's velocity
reported over the cooperative channel. k was set for a 50 degree phase margin
against the identified plant (wn 3.0 rad/s, zeta 0.85, dead time 211 ms).
"""
import numpy as np


def law(e_ned, v_c_ned, k, a_c_ned=None, tau_ff=0.0, max_v=2.0):
    """Horizontal velocity command, NED (north, east), m/s."""
    u = np.asarray(v_c_ned, float) + k * np.asarray(e_ned, float)
    if a_c_ned is not None and tau_ff > 0.0:
        u = u + tau_ff * np.asarray(a_c_ned, float)
    n = np.linalg.norm(u)
    return u * (max_v / n) if n > max_v else u


class Descent:
    """Hold altitude while tracking settles, then descend at a fixed rate.

    Below `cutoff_alt` the marker can no longer be decoded, so the horizontal loop
    is opened and only the carrier feedforward continues. No commitment gate: the
    error is logged at every altitude so a gate can be designed from data.
    """
    def __init__(self, hover_alt, track_s, rate, cutoff_alt):
        self.hover_alt, self.track_s, self.rate, self.cutoff = hover_alt, track_s, rate, cutoff_alt
        self.t0 = None

    def step(self, t, alt):
        """-> (commanded altitude or None for 'descend at rate', loop_closed)."""
        if self.t0 is None:
            self.t0 = t
        if t - self.t0 < self.track_s:
            return self.hover_alt, True
        return None, alt > self.cutoff


# ------------------------------------------------------------------ for selftest
def sopdt_step(k, wn=3.0, zeta=0.85, t_dead=0.211, dt=0.01, T=12.0):
    """Closed-loop position response to a unit carrier step, with the identified plant.

    Plant: commanded velocity -> achieved velocity is second order with a transport
    delay; position integrates it. The loop closes on position error. Returns the
    time axis and the vehicle position, for an overshoot sanity check only.
    """
    n = int(T / dt); delay = int(round(t_dead / dt))
    pos = 0.0; vel = 0.0; acc = 0.0
    hist = [0.0] * (delay + 1)
    out = np.zeros(n)
    for i in range(n):
        e = 1.0 - pos
        u = k * e                                     # carrier is stationary after the step
        hist.append(u); u_d = hist.pop(0)
        # explicit 2nd-order: vel'' + 2 zeta wn vel' + wn^2 vel = wn^2 u_d
        jerk = wn*wn*(u_d - vel) - 2*zeta*wn*acc
        acc += jerk * dt
        vel += acc * dt
        pos += vel * dt
        out[i] = pos
    return np.arange(n) * dt, out
