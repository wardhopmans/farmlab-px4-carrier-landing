"""The control law. This file is the thesis; everything else is plumbing.

    u = v_c + fb(e)           horizontal, NED; fb is P, PI or PID on the error
    v_z = descent rate        once tracking has settled; closed on the camera to the last decode

e is the NED vector from the vehicle to the aim point, measured by the camera from every
marker in view; v_c the carrier's velocity, estimated on board from the markers (estimate.py)
or from the differenced position fix, or left out indoors, where the autopilot's frame rides
on the markers. k was set for a 50 degree phase margin against the identified plant
(wn 4.0 rad/s, zeta 1.15, dead time 200 ms on this stack; 3.0 / 0.85 / 211 ms before).
"""
import math
import numpy as np


def law(e_ned, v_c_ned, k, a_c_ned=None, tau_ff=0.0, max_v=2.0, fb=None, t_det=0.0, dt=0.05, allow_i=True):
    """Horizontal velocity command, NED (north, east), m/s.

    u = v_c + feedback(e) [+ tau_ff * a_c].  With fb=None the feedback is k*e.
    """
    u_fb = fb.step(e_ned, t_det, dt, allow_i) if fb is not None else k * np.asarray(e_ned, float)
    u = np.asarray(v_c_ned, float) + u_fb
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
        self.t0 = None; self.descending = False; self.hold_alt = None

    def step(self, t, alt, settled=True, hold=False):
        """-> (commanded altitude or None for 'descend at rate', loop_closed). `settled`: the hover is
        quiet enough to commit; once the descent has begun it is not re-asked. `hold`: pause the descent
        at the current height (a corner of the deck, 4 Nov 2026) until it is lifted."""
        if self.t0 is None:
            self.t0 = t
        if not self.descending and (t - self.t0 < self.track_s or not settled):
            return self.hover_alt, True
        self.descending = True
        if hold:
            self.hold_alt = alt - 0.08 if self.hold_alt is None else self.hold_alt   # a hand below: no climb back after arresting the sink
            return self.hold_alt, True
        self.hold_alt = None
        return None, alt > self.cutoff


class Feedback:
    """Position-error feedback with selectable terms: 'p', 'pi', 'pid'.

        u_fb = k e  +  (k/ti) ∫ e dt  +  k td de/dt

    The integral is accumulated only while |e| < i_band (conditional integration),
    clamped, and reset whenever the loop opens. Without the band the integrator
    wound up during the 3 m acquisition transient and was still unwinding at
    touchdown, landing the vehicle 40 mm ahead of the aim point every time. The derivative is taken only when a NEW
    detection arrives, over the detection interval, and first-order filtered with
    tau_d, because the error is sampled at the detector's 5-30 Hz, not the loop's.
    Design rule carried from the previous repo's D1: ti = 5 / w_c; td is a free
    choice - a classic ti/4 is far too much for a noisy vision error.
    """
    def __init__(self, k, law='p', ti=5.576, td=0.2, tau_d=0.2, i_max=0.5, i_band=0.5):
        self.k, self.law, self.ti, self.td, self.tau_d, self.i_max = k, law, ti, td, tau_d, i_max
        self.i_band = i_band
        self.reset()

    def reset(self):
        self.i = np.zeros(2); self.e_prev = None; self.t_prev = None; self.d = np.zeros(2)

    def step(self, e, t_det, dt, allow_i=True):
        """e: NED error (m); t_det: timestamp of the detection e came from; dt: loop period."""
        e = np.asarray(e, float); u = self.k * e
        if self.law in ('pi', 'pid'):
            if allow_i and np.linalg.norm(e) < self.i_band:
                self.i = np.clip(self.i + e * dt, -self.i_max * self.ti / self.k, self.i_max * self.ti / self.k)
            u = u + (self.k / self.ti) * self.i
        if self.law == 'pid':
            if self.e_prev is not None and t_det != self.t_prev and t_det > self.t_prev:
                raw = (e - self.e_prev) / (t_det - self.t_prev)
                a = (t_det - self.t_prev) / (self.tau_d + (t_det - self.t_prev))
                self.d = self.d + a * (raw - self.d)
            if t_det != self.t_prev:
                self.e_prev, self.t_prev = e.copy(), t_det
            u = u + self.k * self.td * self.d
        return u


class MPC:
    """Gupta's tracker as a feedback term, on this stack's measurements: a quadratic programme over
    N steps of the relative position x = -e with x[k+1] = x[k] + u_fb[k] dt, cost 14|x|^2 + 8|u_fb|^2
    + 4|du|^2, a soft field-of-view bound on x and |u_fb| <= 1 m/s, as in the shipped controller
    (horizon 20, dt 0.05). u = v_c + u_fb[0], so it is the same law structure with the P/PI/PID map
    replaced by the argmin: the comparison on identical pixels, fusion and carrier estimate."""
    def __init__(self, N=20, dt=0.05, fov_half_deg=21.0, u_max=1.0):
        import cvxpy as cp
        self.cp, self.N, self.dt, self.tan = cp, N, dt, math.tan(math.radians(fov_half_deg))
        self.x0, self.u_prev, self.bound = cp.Parameter(2), cp.Parameter(2), cp.Parameter(nonneg=True)
        X, U, S = cp.Variable((2, N + 1)), cp.Variable((2, N)), cp.Variable((2, N + 1), nonneg=True)
        cons, cost = [X[:, 0] == self.x0], 0
        for k in range(N):
            cons += [X[:, k + 1] == X[:, k] + U[:, k] * dt, X[:, k + 1] <= self.bound + S[:, k + 1],
                     X[:, k + 1] >= -self.bound - S[:, k + 1], U[:, k] <= u_max, U[:, k] >= -u_max]
            cost += 14 * cp.sum_squares(X[:, k + 1]) + 8 * cp.sum_squares(U[:, k]) + 1000 * cp.sum(S[:, k + 1])
            cost += 4 * cp.sum_squares(U[:, k] - (self.u_prev if k == 0 else U[:, k - 1]))
        self.prob, self.U, self.alt = cp.Problem(cp.Minimize(cost), cons), U, 2.5
        self.reset()

    def reset(self):
        self.u_last = np.zeros(2)

    def step(self, e, t_det, dt, allow_i=True):
        self.x0.value = -np.asarray(e, float); self.u_prev.value = self.u_last
        self.bound.value = 0.9 * max(self.alt, 0.5) * self.tan
        self.prob.solve(solver='OSQP', warm_start=True)
        self.u_last = np.array(self.U.value[:, 0]) if self.U.value is not None else self.u_last
        return self.u_last


def centripetal_ned(v_n, v_e, yaw_rate_ned):
    """Carrier acceleration from its velocity and yaw rate: a = w x v, NED (z down)."""
    return np.array([-yaw_rate_ned * v_e, yaw_rate_ned * v_n])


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
