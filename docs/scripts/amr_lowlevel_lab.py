#!/usr/bin/env python3
"""Low-level upgrades for the PROPOSED 4WD version of repo A: battery sag, acceleration feedforward, cross-coupling,
FreeRTOS response time.

    python3 docs/scripts/amr_lowlevel_lab.py            # every table; parts: battery accel coupling rta

The motor is `Wheel` of chapter 2 (first order, 80 ms, Coulomb friction); it was not measured on the robot.
The execution times in the part `rta` are assumptions to be replaced by esp_timer_get_time() readings.
SI units. Requires numpy.
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import ch02_wheel_pid as c2  # noqa: E402
from bench_metrics import step_metrics  # noqa: E402

R, L, CHI = 0.055, 0.223, 1.44            # repo A geometry; chi identified by amr_upgrades_lab.py
V_FULL, V_EMPTY = 12.6, 9.9               # 3S pack, README of repo A, line 80 [V]
V_DROP = 2.0                              # assumed L298N drop at the working current [V]
DT = 0.02


# --8<-- [start:battery]
def sag(v_bat, v_ref=V_FULL, v_drop=V_DROP):
    """Motor voltage relative to the voltage at which the feedforward model was identified."""
    return (v_bat - v_drop) / (v_ref - v_drop)


def motor(rho, gain=1.0, u0=1.0):
    """Wheel of chapter 2 on a sagging battery: w_ss = K rho duty - K U0, so gain drops and breakaway duty rises."""
    return c2.Wheel(gain=c2.K * rho * gain, u0=c2.U0 * u0 / rho)


def compensate(duty, v_bat):
    """Duty that gives the motor the same mean voltage as `duty` did on a full battery."""
    return c2.clamp(duty / sag(v_bat), -1.0, 1.0)
# --8<-- [end:battery]


def run(target, control, wheel=None, dt=DT, voltage=lambda t: V_FULL, comp=False, load=None):
    """target(t) in rad/s; control: an object of chapter 2 with update(target, meas, dt). Returns t, target, speed."""
    wheel, speed, out = wheel or motor(1.0), c2.EdgeTimeSpeed(), []
    for k in range(len(target)):
        t = k * dt
        rho = sag(voltage(t))
        wheel.gain, wheel.u0 = c2.K * rho, c2.U0 / rho + (load(t) if load else 0.0)
        meas = speed.update(wheel.edges, wheel.t_edge, wheel.t)
        duty = control.update(target[k], meas, dt)
        wheel.step(compensate(duty, voltage(t)) if comp else duty, dt)
        out.append((t, target[k], wheel.w))
    return np.array(out).T


def show_battery():
    for v in (V_FULL, 11.1, V_EMPTY):
        rho = sag(v)
        top = c2.K * (rho - c2.U0)
        print(f"  {v:4.1f} V: rho {rho:.3f}, top wheel speed {top:4.1f} rad/s = {top * R:.2f} m/s, breakaway duty {c2.U0 / rho:.2f}")
    target = np.full(150, 5.0)
    for name, make in (("PID + FF of repo A", c2.RepoA), ("PID with expected response", c2.Book)):
        for v, comp in ((V_FULL, False), (V_EMPTY, False), (V_EMPTY, True)):
            t, _, w = run(target, make(), voltage=lambda _: v, comp=comp)
            m = step_metrics(t, w, 5.0)
            print(f"  {name:27s} {v:4.1f} V {'compensated' if comp else 'as is':11s}: rise {1e3 * m['rise']:4.0f} ms, "
                  f"overshoot {100 * m['overshoot']:4.1f} %, settling {1e3 * m['settle']:4.0f} ms")
    for comp in (False, True):
        t, _, w = run(np.full(200, 5.0), c2.Book(), voltage=lambda t: V_FULL - (1.5 if t >= 2 else 0), comp=comp)
        late = w[t >= 2]
        print(f"  1.5 V dip at t = 2 s, {'compensated' if comp else 'as is':11s}: deepest speed error {5 - late.min():.2f} rad/s, "
              f"lost travel {1e3 * R * DT * np.sum(5 - late):.1f} mm")


# --8<-- [start:accel]
class AccelFF:
    """target = speed wanted at the END of this period. Duty = u0 sign(w) + (w + tau dw/dt) / K + PI.

    The PI compares the measurement (mean speed of the last period) with the mean the plan had for that period,
    so with an exact model it stays at zero, during ramps too.
    """

    def __init__(self, tau=c2.TAU, u_min=c2.U0):
        self.pid, self.tau, self.u_min, self.prev, self.expected = c2.Pid(), tau, u_min, 0.0, 0.0

    def update(self, target, meas, dt):
        mean, alpha = (target + self.prev) / 2, (target - self.prev) / dt
        ff = 0.0
        if max(abs(target), abs(self.prev)) > 0.05:
            ff = math.copysign(self.u_min, mean) + (mean + self.tau * alpha) / c2.K
        duty = self.pid.update(self.expected, meas, dt, ff)
        self.prev, self.expected = target, mean
        return duty
# --8<-- [end:accel]


def trapezoid(top, acc, hold=1.0, dt=DT):
    up = np.arange(0, top, acc * dt)
    return np.concatenate([up, np.full(round(hold / dt), top), up[::-1], np.zeros(20)])


def show_accel():
    ref = trapezoid(5.0, 0.8 / R)
    for name, make in (("PID + FF of repo A", c2.RepoA), ("PID with expected response", c2.Book), ("acceleration FF", AccelFF)):
        t, r, w = run(ref, make())
        e = r - w
        print(f"  ramp 0.8 m/s^2, {name:27s}: RMS error {np.sqrt((e ** 2).mean()):.2f} rad/s, "
              f"peak {np.abs(e).max():.2f} rad/s, largest position error {1e3 * R * DT * np.abs(np.cumsum(e)).max():.1f} mm")


# --8<-- [start:coupling]
def contour_error(delta, ref):
    """Part of the wheel position error that bends the path. The part along ref only delays the robot."""
    n = ref @ ref
    return delta - ref * (ref @ delta) / n if n > 1e-9 else delta


class CrossCoupled:
    """One speed loop per wheel. The set point of each wheel also removes the contour error of the whole set."""

    def __init__(self, n, kc=1.5):
        self.loops, self.kc, self.delta = [AccelFF() for _ in range(n)], kc, np.zeros(n)

    def update(self, ref, meas, travel_error, dt):
        """travel_error = integral of (ref - true wheel speed), from encoder counts [rad]."""
        self.delta = np.asarray(travel_error)
        goal = ref + self.kc * contour_error(self.delta, ref)
        return [c.update(g, m, dt) for c, g, m in zip(self.loops, goal, meas)]
# --8<-- [end:coupling]


def follow(ref, kc, gains, load, seconds=6.0, dt=DT):
    """Four wheels fl, fr, rl, rr at constant speeds `ref`. Returns heading error across the path [rad], path lag [m]."""
    kappa = (ref[1] - ref[0]) * 2 / (CHI * L * (ref[0] + ref[1]))       # curvature: a pure delay turns the robot too
    wheels = [motor(1.0, g) for g in gains]
    speeds, ctl = [c2.EdgeTimeSpeed() for _ in ref], CrossCoupled(len(ref), kc)
    out = []
    for k in range(round(seconds / dt)):
        t = k * dt
        scale = min(1.0, t / 0.5)                           # soft start
        meas = [s.update(w.edges, w.t_edge, w.t) for s, w in zip(speeds, wheels)]
        want = ref * (0.5 * scale * min(t, 0.5) + max(0.0, t - 0.5))      # ideal wheel angle
        delta = want - np.array([w.edges * c2.Q_EDGE for w in wheels])
        duty = ctl.update(ref * scale, meas, delta, dt)
        for i, (w, u) in enumerate(zip(wheels, duty)):
            w.u0 = c2.U0 + load(i, t)
            w.step(u, dt)
        e = want - np.array([w.angle for w in wheels])
        side = R * np.array([e[0] + e[2], e[1] + e[3]]) / 2
        out.append(((side[1] - side[0]) / (CHI * L) - kappa * side.mean(), side.mean()))
    return np.array(out)


def show_coupling():
    straight, arc = np.full(4, 5.0), np.array([3.6, 6.4, 3.6, 6.4])
    bump = lambda i, t: 0.3 if i in (0, 2) and 3.0 <= t < 3.5 else 0.0      # left wheels climb a cable
    gains = (0.92, 1.05, 0.95, 1.08)
    for name, ref in (("straight", straight), ("arc", arc)):
        for kc in (0.0, 1.5, 4.0, 12.0, 30.0):
            e = follow(ref, kc, gains, bump)
            print(f"  {name:8s} kc {kc:4.1f}: heading error, worst {math.degrees(np.abs(e[:, 0]).max()):.2f} deg, "
                  f"mean of the last second {math.degrees(np.abs(e[-50:, 0]).mean()):.2f} deg, path lag {1e3 * e[-1, 1]:.1f} mm")


# --8<-- [start:rta]
def response_time(tasks, blocking=0.0):
    """Worst-case response of every task on one core, fixed-priority preemptive (Joseph and Pandya).

    tasks: [(name, C, T)] in seconds, highest priority first. blocking: longest critical section below.
    """
    out = []
    for i, (name, c, period) in enumerate(tasks):
        r = c + blocking
        while True:
            new = c + blocking + sum(math.ceil(r / t - 1e-12) * cj for _, cj, t in tasks[:i])
            if new == r or new > 10 * period:
                break
            r = new
        out.append((name, new, new <= period))
    return out
# --8<-- [end:rta]


def show_rta():
    edges = 800 * 10.0 / (2 * math.pi)                      # quadrature edges per second of one wheel at 10 rad/s
    print(f"  {edges:.0f} edges/s per wheel at 10 rad/s, {4 * edges:.0f} for four wheels, 3 us each = {4 * edges * 3e-6:.1%} of a core")
    for title, isr, control in (("4 encoders by interrupt, control 50 Hz", 3e-6, 0.020),
                                ("4 encoders by interrupt, control 200 Hz", 3e-6, 0.005),
                                ("4 encoders by PCNT, control 200 Hz", 0.0, 0.005)):
        tasks = ([(f"isr{i}", isr, 1 / edges) for i in range(4)] if isr else []) + [
            ("control", 0.4e-3, control), ("imu", 0.6e-3, 0.005), ("microros", 6e-3, 0.0333)]
        rows = response_time(tasks, blocking=50e-6)
        print(f"  {title}: U = {sum(c / t for _, c, t in tasks):.2f}; "
              + ", ".join(f"{n} {1e3 * r:.2f} ms{'' if ok else ' MISSES'}" for n, r, ok in rows if not n.startswith("isr")))


PARTS = dict(battery=show_battery, accel=show_accel, coupling=show_coupling, rta=show_rta)


def main(argv):
    for name in argv or PARTS:
        print(f"== {name}")
        PARTS[name]()


if __name__ == "__main__":
    main(sys.argv[1:])
