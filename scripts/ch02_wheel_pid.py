#!/usr/bin/env python3
"""Chapter 2: wheel speed control. Motor identification, speed estimation, PID, feedforward.

Run from the repo root to print every number used in the chapter:
    python3 docs/scripts/ch02_wheel_pid.py
Units are SI (rad, s); duty is dimensionless in [-1, 1]. Requires numpy.
"""
import math

import numpy as np

# Values of repo A (firmware_esp32/include/robot_config.h).
T = 0.02                                 # control period [s]
KP, KI, KD, I_MAX = 0.05, 0.60, 0.0, 0.80
ALPHA = 0.5                              # EMA factor of the measured wheel speed
W_FULL, U_MIN = 10.0, 0.35               # feedforward model: speed at duty 1 [rad/s], breakaway duty
EDGES_PER_REV = 400                      # single-channel encoder, both edges
Q_EDGE = 2 * math.pi / EDGES_PER_REV     # wheel angle per edge [rad]

# Simulated motor. K and U0 match the feedforward model above; TAU comes from WheelSim in the repo's
# test_pid. None of them was measured on the real robot.
K, U0, TAU = W_FULL / (1 - U_MIN), U_MIN, 0.08


def clamp(x, lo, hi):
    return min(max(x, lo), hi)


class Wheel:
    """First-order motor with Coulomb friction and a single-channel encoder."""

    def __init__(self, gain=K, u0=U0, tau=TAU):
        self.gain, self.u0, self.tau = gain, u0, tau
        self.w = self.angle = self.t = self.t_edge = 0.0
        self.blocked = False

    @property
    def edges(self):
        return math.floor(self.angle / Q_EDGE)

    def step(self, duty, dt=T, sub=200):
        h = dt / sub
        for _ in range(sub):
            if self.blocked or (self.w == 0.0 and abs(duty) <= self.u0):
                self.w = 0.0
            else:
                direction = math.copysign(1.0, self.w if self.w else duty)
                w = self.w + h / self.tau * (self.gain * (duty - self.u0 * direction) - self.w)
                self.w = 0.0 if w * direction < 0 else w      # friction stops, never reverses
            before = self.edges
            self.angle += self.w * h
            self.t += h
            if self.edges != before:                          # interpolate the edge time
                edge_angle = max(self.edges, before) * Q_EDGE
                self.t_edge = self.t - (self.angle - edge_angle) / self.w
        return self


# --8<-- [start:identify]
def fit_step(t, angle, t_settled):
    """One duty step at t = 0. Late angle samples follow angle = w_ss * (t - tau)."""
    late = t >= t_settled
    w_ss, c = np.polyfit(t[late], angle[late], 1)
    return w_ss, -c / w_ss


def fit_static(duty, w_ss):
    """w_ss = K * (duty - u0) -> (K, u0). Needs at least two duty levels above breakaway."""
    gain, c = np.polyfit(duty, w_ss, 1)
    return gain, -c / gain
# --8<-- [end:identify]


# --8<-- [start:speed]
class CountSpeed:
    """Edges per control period, then an exponential moving average (method of repo A)."""

    def __init__(self, alpha=ALPHA):
        self.alpha, self.count, self.w = alpha, 0, 0.0

    def update(self, count, dt):
        raw = (count - self.count) * Q_EDGE / dt
        self.count = count
        self.w += self.alpha * (raw - self.w)
        return self.w


class EdgeTimeSpeed:
    """Edges divided by the time between the edges themselves (M/T method)."""

    def __init__(self):
        self.count, self.t_edge, self.w = 0, 0.0, 0.0

    def update(self, count, t_edge, now):
        """count: signed edge count; t_edge: time of the latest edge; now: time of this call [s]."""
        n = count - self.count
        if n and t_edge > self.t_edge:
            self.w = n * Q_EDGE / (t_edge - self.t_edge)
            self.count, self.t_edge = count, t_edge
        elif now > self.t_edge:                    # no new edge: the wheel is slower than one edge
            bound = Q_EDGE / (now - self.t_edge)   # per elapsed time
            self.w = clamp(self.w, -bound, bound)
        return self.w
# --8<-- [end:speed]


# --8<-- [start:pid]
class Pid:
    """Discrete PID: derivative on the measurement, conditional integration.

    With ff = 0 and limits -1, 1 this is PidController::update of repo A.
    """

    def __init__(self, kp=KP, ki=KI, kd=KD, i_max=I_MAX, d_tau=0.02):
        self.kp, self.ki, self.kd, self.i_max, self.d_tau = kp, ki, kd, i_max, d_tau
        self.reset()

    def reset(self):
        self.i, self.d, self.prev = 0.0, 0.0, None

    def update(self, target, meas, dt, ff=0.0, lo=-1.0, hi=1.0):
        """target, meas [rad/s] -> duty. ff is added inside, so lo and hi bound the real duty."""
        e = target - meas
        if self.prev is not None:
            d_raw = -(meas - self.prev) / dt
            self.d += dt / (self.d_tau + dt) * (d_raw - self.d)
        self.prev = meas

        base = ff + self.kp * e + self.kd * self.d
        i = clamp(self.i + self.ki * e * dt, -self.i_max, self.i_max)
        if base + i > hi and e > 0:
            i = max(self.i, min(i, hi - base))     # integrate up to the limit, never past it
        elif base + i < lo and e < 0:
            i = min(self.i, max(i, lo - base))
        self.i = i
        return clamp(base + i, lo, hi)
# --8<-- [end:pid]


# --8<-- [start:feedforward]
def feedforward(target, w_full=W_FULL, u_min=U_MIN, stop=0.1):
    """Duty that holds `target` [rad/s] in steady state according to the static motor model."""
    if abs(target) < stop:
        return 0.0
    u = min(u_min + (1 - u_min) * abs(target) / w_full, 1.0)
    return math.copysign(u, target)


class RepoA:
    """Repo A: the PID saturates on its own, then feedforward is added and clamped again."""

    def __init__(self):
        self.pid = Pid()

    def update(self, target, meas, dt):
        return clamp(self.pid.update(target, meas, dt) + feedforward(target), -1.0, 1.0)


class Book:
    """Feedforward inside the PID, which only corrects deviations from the expected response."""

    def __init__(self, tau=TAU, alpha=ALPHA, w_full=W_FULL):
        self.pid, self.tau, self.alpha, self.w_full = Pid(), tau, alpha, w_full
        self.w = self.y = 0.0                   # expected wheel speed and expected measurement

    def update(self, target, meas, dt):
        duty = self.pid.update(self.y, meas, dt, feedforward(target, self.w_full),
                               lo=0.0 if target > 0 else -1.0, hi=0.0 if target < 0 else 1.0)
        goal = clamp(target, -self.w_full, self.w_full)     # speed that feedforward can reach
        a = math.exp(-dt / self.tau)
        mean = goal + (self.w - goal) * self.tau * (1 - a) / dt     # average over the next period
        self.w = goal + (self.w - goal) * a
        self.y += self.alpha * (mean - self.y)              # same EMA as the measurement
        return duty
# --8<-- [end:feedforward]


def gains(gain, tau, wn, zeta):
    """PI gains that put both poles of the continuous model at natural frequency wn [rad/s]."""
    return (2 * zeta * wn * tau - 1) / gain, wn * wn * tau / gain


def loop_poles(gain=K, tau=TAU, kp=KP, ki=KI, alpha=ALPHA, dt=T):
    """Exact discrete poles: ZOH motor, speed averaged over the period, EMA, PI.  x = [w, y, I]."""
    a = math.exp(-dt / tau)
    b = gain * (1 - a)                               # w+ = a*w + b*v
    m1 = tau * (1 - a) / dt                          # mean speed over the period = m1*w + m2*v
    m2 = gain * (1 - m1)
    row_w = np.array([a, -b * kp, b])                # v = I - kp*y (reference and offset dropped)
    row_y = np.array([alpha * m1, 1 - alpha - alpha * m2 * kp, alpha * m2])
    row_i = np.array([0.0, 0.0, 1.0]) - ki * dt * row_y
    return np.linalg.eigvals(np.vstack([row_w, row_y, row_i]))


def damping(poles, dt=T):
    """Smallest damping ratio among the poles, from s = ln(z) / dt."""
    s = np.log(poles.astype(complex)) / dt
    return float(np.min(-s.real / np.abs(s)))


def critical(name, **kw):
    """How many times one gain ("kp", "ki", or "gain" of the motor) can grow before |z| = 1."""
    base = {"kp": KP, "ki": KI, "gain": K}[name]
    lo, hi = 1.0, 200.0
    for _ in range(60):
        mid = (lo + hi) / 2
        stable = np.abs(loop_poles(**{**kw, name: base * mid})).max() < 1
        lo, hi = (mid, hi) if stable else (lo, mid)
    return lo


class PlainPid(RepoA):
    """PID alone, without feedforward."""

    def __init__(self, kp=KP, ki=KI):
        self.pid = Pid(kp, ki)

    def update(self, target, meas, dt):
        return self.pid.update(target, meas, dt)


def measure_speed(est, speed, seconds=4.0, seed=0):
    """Feed an estimator with ideal edges of angle(t) = integral of speed(t). Returns errors [rad/s].

    Edge times carry 0..5 us of assumed interrupt latency. The first second is dropped.
    """
    rng = np.random.default_rng(seed)
    t = np.arange(0, seconds, 1e-5)
    angle = np.concatenate([[0.0], np.cumsum(speed(t))[:-1] * 1e-5]) + rng.uniform(0, Q_EDGE)
    count = np.floor(angle / Q_EDGE).astype(int)
    t_edges = np.interp(np.arange(1, count[-1] + 1) * Q_EDGE, angle, t)
    t_edges += rng.uniform(0, 5e-6, len(t_edges))
    err = []
    for k in range(1, round(seconds / T)):
        now = k * T
        n = int(np.searchsorted(t_edges, now, side="right"))
        if isinstance(est, EdgeTimeSpeed):
            w = est.update(n, t_edges[n - 1] if n else 0.0, now)
        else:
            w = est.update(n, T)
        if now >= 1.0:
            err.append(w - speed(np.array([now]))[0])
    return np.array(err)


def simulate(ctrl, target, seconds, wheel=None, blocked=lambda t: False):
    """Closed loop with the quantised encoder. Returns arrays t, w, duty, integral."""
    wheel, speed, log = wheel or Wheel(), CountSpeed(), []
    for k in range(round(seconds / T)):
        t = k * T
        duty = ctrl.update(target(t), speed.update(wheel.edges, T), T)
        wheel.blocked = blocked(t)
        wheel.step(duty, sub=40)
        log.append((t + T, wheel.w, duty, ctrl.pid.i))
    return np.array(log).T


def settle_time(t, w, target, tol, t0=0.0):
    outside = t[np.abs(w - target) > tol * abs(target)]
    return (outside[-1] if len(outside) else t0) - t0


def duty_step(duty, seconds=1.5, **motor):
    """Log (t, encoder angle) every period after a duty step at t = 0, as firmware could."""
    wheel, t, angle = Wheel(**motor), [0.0], [Q_EDGE / 2]
    for k in range(round(seconds / T)):
        wheel.step(duty)
        t.append((k + 1) * T)
        angle.append((wheel.edges + 0.5) * Q_EDGE)          # mean angle for this count
    return np.array(t), np.array(angle)


def main():
    r = 0.2 / 0.055                                        # wheel speed at 0.2 m/s
    print(f"2.1 one edge = {Q_EDGE * 1e3:.3f} mrad; target at 0.2 m/s = {r:.4f} rad/s; K = {K:.3f}")

    print("2.2 identification (simulated motor: K=%.3f u0=%.3f tau=%.3f)" % (K, U0, TAU))
    duties, speeds, taus = (0.45, 0.60, 0.80, 1.00), [], []
    for u in duties:
        w_ss, tau = fit_step(*duty_step(u), t_settled=0.5)
        speeds.append(w_ss)
        taus.append(tau)
        print(f"  duty {u:.2f}: w_ss={w_ss:.4f} rad/s tau={tau * 1e3:.1f} ms")
    gain, u0 = fit_static(duties, speeds)
    print(f"  fit: K={gain:.3f} u0={u0:.4f} tau={np.mean(taus) * 1e3:.1f} ms -> "
          f"OPENLOOP_FULL_SPEED={gain * (1 - u0):.3f} OPENLOOP_MIN_DUTY={u0:.3f}")
    cmd = 0.1 / 0.055
    print(f"  one-speed method at 0.1 m/s: u0 wrong by 0.05 changes the speed by {K * 0.05:.3f} rad/s "
          f"= {K * 0.05 / cmd * 100:.0f} % of {cmd:.3f}")

    print("2.3 speed estimation")
    q = Q_EDGE / T
    print(f"  one edge per period = {q:.4f} rad/s; predicted EMA rms {q / 6:.3f}")
    for w in (1.0, r, 8.0):
        rms = [math.sqrt(np.mean([np.mean(measure_speed(make(), lambda t: np.full_like(t, w0), 3.0, s) ** 2)
                                  for s in range(12)]))
               for w0 in [w] for make in (lambda: CountSpeed(1.0), CountSpeed, EdgeTimeSpeed)]
        f = w / q % 1
        print(f"  w={w:.3f}: rms error raw {rms[0]:.4f} (predicted {q * math.sqrt(f * (1 - f)):.4f})  EMA {rms[1]:.4f}  edge time {rms[2]:.5f} rad/s")
    acc = 0.8 / 0.055
    lag = [-np.mean(measure_speed(e, lambda t: acc * t, 2.0)) / acc * 1e3
           for e in (CountSpeed(1.0), CountSpeed(), EdgeTimeSpeed())]
    print(f"  delay on a ramp of {acc:.2f} rad/s^2: raw {lag[0]:.1f} ms, EMA {lag[1]:.1f} ms, edge time {lag[2]:.1f} ms")

    print("2.4 PI design")
    wn = math.sqrt(K * KI / TAU)
    print(f"  repo gains, continuous model: wn={wn:.2f} rad/s zeta={(1 + K * KP) / (2 * math.sqrt(K * KI * TAU)):.3f}")
    p = loop_poles()
    print(f"  exact poles: {np.round(p, 4)}; slowest time constant {-T / math.log(np.abs(p).max()) * 1e3:.0f} ms")
    print("  stable up to: Ki x%.1f, Kp x%.1f, motor gain x%.1f" %
          (critical("ki"), critical("kp"), critical("gain")))
    for wn in (8, 10, 15, 20, 30):
        kp, ki = gains(K, TAU, wn, 1.0)
        t, w, u, _ = simulate(PlainPid(kp, ki), lambda t: r, 3)
        print(f"  wn={wn:2d}: wn*Td={wn * 0.04:.2f} Kp={kp:.4f} Ki={ki:.3f} true zeta={damping(loop_poles(kp=kp, ki=ki)):.2f}"
              f" overshoot={(w.max() / r - 1) * 100:.0f} % settle5={settle_time(t, w, r, 0.05):.2f} s "
              f"ripple={w[-50:].std():.3f} rad/s")
    print(f"  zeta = 1 needs wn > {1 / (2 * TAU):.2f} rad/s for Kp > 0")
    pid, e = Pid(), r - 3.0
    print(f"  one step at target {r:.3f}, measured 3.0: e={e:.4f} P={KP * e:.4f} dI={KI * e * T:.5f} "
          f"duty={pid.update(r, 3.0, T):.5f}")

    print("2.5 feedforward and windup")
    print(f"  ff({r:.3f})={feedforward(r):.4f}; duty at the first period = {feedforward(r) + KP * r + KI * r * T:.4f}")
    t, w, u, i = simulate(RepoA(), lambda t: r, 3)
    print(f"  final I: with ff {i[-1]:.4f}; ", end="")
    t, w, u, i = simulate(PlainPid(), lambda t: r, 3)
    print(f"without ff {i[-1]:.4f}")
    e2 = 0.2 * r
    print(f"  excess I when stuck: {I_MAX - (1 - feedforward(r) - KP * r):.4f}; at 20 % overspeed the duty stays "
          f"saturated for {(I_MAX - (1 - feedforward(r) + KP * e2)) / (KI * e2):.3f} s")
    for name, make in (("PID", PlainPid), ("repo", RepoA), ("book", Book)):
        t, w, u, i = simulate(make(), lambda t: r, 3)
        row = f"  {name:4s} step: overshoot {(w.max() / r - 1) * 100:3.0f} % settle5 {settle_time(t, w, r, 0.05):.2f} s"
        t, w, u, i = simulate(make(), lambda t: r, 4, blocked=lambda t: 0.5 <= t < 1.3)
        m = t > 1.3
        row += (f" | blocked 0.8 s: I={i[t <= 1.3][-1]:.3f} peak {w[m].max():.2f} rad/s "
                f"({(w[m].max() / r - 1) * 100:.0f} %) extra {(w - r)[m].sum() * T * 55:.0f} mm")
        t, w, u, i = simulate(make(), lambda t: 12.0 if t < 1.5 else 5.0, 4)
        m = t > 1.5
        row += f" | 12->5: settle10 {settle_time(t, w, 5.0, 0.10, 1.5):.2f} s extra {(w - 5)[m].sum() * T * 55:.0f} mm"
        print(row)
    print("  overshoot on other motors (repo / book):")
    for label, kw in (("K -20 %", {"gain": 0.8 * K}), ("K +30 %", {"gain": 1.3 * K}), ("u0 0.25", {"u0": 0.25}),
                      ("u0 0.42", {"u0": 0.42}), ("tau 0.05", {"tau": 0.05}), ("tau 0.12", {"tau": 0.12})):
        o = [(simulate(make(), lambda t: r, 3, Wheel(**kw))[1].max() / r - 1) * 100 for make in (RepoA, Book)]
        print(f"    {label:8s} {o[0]:3.0f} % / {o[1]:3.0f} %")
    ramp = [(simulate(make(), lambda t: min(r, acc * t), 3)[1].max() / r - 1) * 100 for make in (RepoA, Book)]
    print(f"    ramp at 0.8 m/s^2: {ramp[0]:.0f} % / {ramp[1]:.0f} %")
    print(f"  reachable speed {W_FULL} rad/s = {W_FULL * 0.055:.2f} m/s; repo limit 15 rad/s; "
          f"(0.40, 3.0) needs {(0.4 + 3.0 * 0.1115) / 0.055:.2f}")


if __name__ == "__main__":
    main()
