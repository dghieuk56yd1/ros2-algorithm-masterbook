#!/usr/bin/env python3
"""Chapter 1: differential-drive kinematics, odometry, covariance and calibration.

Run from the repo root to print every number used in the chapter:
    python3 docs/scripts/ch01_diff_drive.py
Units are SI (m, rad, s). Frames: poses in `odom`, twists in the robot body frame.
Requires numpy.
"""
import math

import numpy as np

# Parameters of repo A (firmware_esp32/include/robot_config.h).
R, L = 0.055, 0.223              # wheel radius, wheel separation [m]
TICKS_PER_REV = 800              # x4 ticks per wheel revolution
V_MAX, W_MAX = 0.40, 3.0         # command limits [m/s], [rad/s]
WHEEL_MAX = 15.0                 # wheel speed limit [rad/s]


# --8<-- [start:kinematics]
def inverse(v, w, r=R, l=L):
    """Body twist (v [m/s], w [rad/s]) -> wheel speeds (left, right) [rad/s]."""
    return (v - w * l / 2) / r, (v + w * l / 2) / r


def forward(wl, wr, r=R, l=L):
    """Wheel speeds (left, right) [rad/s] -> body twist (v, w)."""
    return r * (wr + wl) / 2, r * (wr - wl) / l


def limit_wheels(wl, wr, w_max):
    """Scale both wheels by one factor so that max(|wl|, |wr|) <= w_max."""
    peak = max(abs(wl), abs(wr))
    s = min(1.0, w_max / peak) if peak > 0 else 1.0
    return s * wl, s * wr
# --8<-- [end:kinematics]


# --8<-- [start:odometry]
def wrap(a):
    """Wrap an angle to (-pi, pi]."""
    return math.pi - (math.pi - a) % (2 * math.pi)


def sinc(x):
    """sin(x)/x, with its Taylor series near zero."""
    return math.sin(x) / x if abs(x) > 1e-4 else 1 - x * x / 6


def tick_delta(now, prev):
    """Signed difference of two int32 counters, correct across one overflow."""
    return (now - prev + 2**31) % 2**32 - 2**31


def odom_step(pose, dl, dr, l=L):
    """Exact-arc update. pose = (x, y, theta) in odom; dl, dr = wheel travel [m]."""
    x, y, th = pose
    ds, dth = (dr + dl) / 2, (dr - dl) / l
    chord, beta = ds * sinc(dth / 2), th + dth / 2
    return x + chord * math.cos(beta), y + chord * math.sin(beta), wrap(th + dth)
# --8<-- [end:odometry]


def euler_step(pose, dl, dr, l=L):
    """First-order update, only for the comparison in section 1.3."""
    x, y, th = pose
    ds, dth = (dr + dl) / 2, (dr - dl) / l
    return x + ds * math.cos(th), y + ds * math.sin(th), wrap(th + dth)


def midpoint_step(pose, dl, dr, l=L):
    """Second-order update: Euler with the heading at mid-step."""
    x, y, th = pose
    ds, dth = (dr + dl) / 2, (dr - dl) / l
    return x + ds * math.cos(th + dth / 2), y + ds * math.sin(th + dth / 2), wrap(th + dth)


# --8<-- [start:covariance]
def cov_step(P, th, dl, dr, k, l=L):
    """Propagate the 3x3 pose covariance over one step.

    P: covariance of (x, y, theta); th: heading before the step.
    k [m]: wheel travel variance per metre, Var(dl) = k*|dl|, Var(dr) = k*|dr|.
    """
    ds, dth = (dr + dl) / 2, (dr - dl) / l
    c, s = math.cos(th + dth / 2), math.sin(th + dth / 2)
    F = np.array([[1, 0, -ds * s], [0, 1, ds * c], [0, 0, 1]])
    a = ds / (2 * l)
    G = np.array([[c / 2 + a * s, c / 2 - a * s],      # columns: dl, dr
                  [s / 2 - a * c, s / 2 + a * c],
                  [-1 / l, 1 / l]])
    Q = np.diag([k * abs(dl), k * abs(dr)])
    return F @ P @ F.T + G @ Q @ G.T
# --8<-- [end:covariance]


# --8<-- [start:calibration]
def calibrate_radius(r_old, d_odom, d_true):
    """Straight run: d_odom from /odom, d_true from a tape measure [m]."""
    return r_old * d_true / d_odom


def calibrate_separation(l_old, yaw_odom, yaw_true, r_ratio=1.0):
    """Spin in place. r_ratio = r_new / r_old if the spin was recorded with the old radius."""
    return l_old * abs(yaw_odom / yaw_true) * r_ratio


def radius_ratio(d, y_offset, l=L):
    """r_right / r_left from the sideways drift y_offset after a run that /odom calls straight."""
    dth = 2 * math.atan2(y_offset, d)      # chord angle = dth / 2
    arc = math.hypot(d, y_offset) / sinc(dth / 2)
    e = dth * l / (2 * arc)                # (r_right - r_left) / (r_right + r_left)
    return (1 + e) / (1 - e)
# --8<-- [end:calibration]


def run(step, pose, dl, dr, n, l=L):
    for _ in range(n):
        pose = step(pose, dl, dr, l)
    return pose


def monte_carlo(dl, dr, n, k, l=L, samples=20000, seed=1):
    """Sample covariance of (x, y, theta) after n noisy steps. Theta is not wrapped."""
    rng = np.random.default_rng(seed)
    x = y = th = np.zeros(samples)
    for _ in range(n):
        nl = dl + rng.normal(0, math.sqrt(k * abs(dl)), samples)
        nr = dr + rng.normal(0, math.sqrt(k * abs(dr)), samples)
        ds, dth = (nr + nl) / 2, (nr - nl) / l
        chord, beta = ds * np.sinc(dth / 2 / np.pi), th + dth / 2
        x, y, th = x + chord * np.cos(beta), y + chord * np.sin(beta), th + dth
    return np.cov(np.vstack([x, y, th]))


def propagate(dl, dr, n, k, l=L):
    P, pose = np.zeros((3, 3)), (0.0, 0.0, 0.0)
    for _ in range(n):
        P = cov_step(P, pose[2], dl, dr, k, l)
        pose = odom_step(pose, dl, dr, l)
    return P


def main():
    print("1.2 kinematics")
    wl, wr = inverse(0.2, 0.5)
    print(f"  inverse(0.2, 0.5)      -> wl={wl:.4f} wr={wr:.4f} rad/s; forward -> {forward(wl, wr)}")
    wl, wr = inverse(V_MAX, W_MAX)
    print(f"  inverse(v_max, w_max)  -> wl={wl:.3f} wr={wr:.3f} rad/s (limit {WHEEL_MAX})")
    sl, sr = limit_wheels(wl, wr, 10.0)
    v, w = forward(sl, sr)
    print(f"  scaled to 10 rad/s     -> wl={sl:.3f} wr={sr:.3f}; v={v:.4f} w={w:.4f} kappa={w / v:.3f}")
    v, w = forward(wl, min(wr, 10.0))
    print(f"  right wheel clipped    -> v={v:.4f} w={w:.4f} kappa={w / v:.3f}")
    cv, cw = min(0.6, V_MAX), min(1.5, W_MAX)
    print(f"  cmd (0.6, 1.5) clipped -> ({cv}, {cw}): kappa {1.5 / 0.6:.3f} -> {cw / cv:.3f}")

    print("1.3 odometry")
    tick = 2 * math.pi * R / TICKS_PER_REV
    print(f"  one tick = {tick * 1e3:.4f} mm; one single-channel edge = {2 * tick * 1e3:.4f} mm, "
          f"{2 * tick / L * 1e3:.3f} mrad of heading")
    dl, dr = 40 * tick, 72 * tick
    ds, dth = (dl + dr) / 2, (dr - dl) / L
    print(f"  ticks 40/72: dl={dl:.6f} dr={dr:.6f} ds={ds:.6f} dth={dth:.6f}")
    p0 = (1.0, 2.0, math.radians(30))
    print(f"  exact    {odom_step(p0, dl, dr)}")
    print(f"  midpoint {midpoint_step(p0, dl, dr)}")
    print(f"  euler    {euler_step(p0, dl, dr)}")
    v, w = 0.2, 0.5
    end = (v / w * math.sin(math.pi / 2), v / w * (1 - math.cos(math.pi / 2)))
    for hz in (50, 10, 5):
        t = math.pi / 2 / w
        n = round(t * hz)
        dt = t / n
        a, b = (v - w * L / 2) * dt, (v + w * L / 2) * dt
        err = [math.dist(run(f, (0.0, 0.0, 0.0), a, b, n)[:2], end) for f in (euler_step, midpoint_step, odom_step)]
        print(f"  quarter turn R=0.4 m at {hz:2d} Hz (n={n}): euler {err[0] * 1e3:.3f} mm, "
              f"midpoint {err[1] * 1e3:.5f} mm, exact {err[2] * 1e3:.1e} mm")

    v, a = 0.2, 1.0                     # speed at reversal [m/s], assumed deceleration [m/s^2]
    print(f"  single-channel sign flip: coast {v * v / (2 * a) * 1e3:.0f} mm, "
          f"odometry error {v * v / a * 1e3:.0f} mm")

    print("1.4 covariance, k = 1e-5 m (assumed)")
    k, d, n = 1e-5, 2.0, 500
    P = propagate(d / n, d / n, n, k)
    M = monte_carlo(d / n, d / n, n, k)
    print(f"  straight 2 m: sx={math.sqrt(P[0, 0]) * 1e3:.3f} mm sy={math.sqrt(P[1, 1]) * 1e3:.2f} mm "
          f"sth={math.degrees(math.sqrt(P[2, 2])):.3f} deg")
    print(f"  Monte Carlo : sx={math.sqrt(M[0, 0]) * 1e3:.3f} mm sy={math.sqrt(M[1, 1]) * 1e3:.2f} mm "
          f"sth={math.degrees(math.sqrt(M[2, 2])):.3f} deg")
    print(f"  closed form : sx={math.sqrt(k * d / 2) * 1e3:.3f} mm "
          f"sy={math.sqrt(2 * k * d**3 / (3 * L * L)) * 1e3:.2f} mm "
          f"sth={math.degrees(math.sqrt(2 * k * d) / L):.3f} deg")
    print(f"  sy reaches the fixed sqrt(1e-3) = {math.sqrt(1e-3) * 1e3:.1f} mm at D = "
          f"{(1e-3 * 3 * L * L / (2 * k)) ** (1 / 3):.2f} m")
    print(f"  sth reaches the fixed sqrt(1e-2) = {math.degrees(0.1):.2f} deg at D = {1e-2 * L * L / (2 * k):.1f} m")

    print("1.5 calibration")
    r_new = calibrate_radius(R, 2.0, 1.94)
    print(f"  r: {R} * 1.94 / 2.00 = {r_new:.5f} m")
    yaw = 2 * math.pi * 5.2
    print(f"  L, radius already fixed : {calibrate_separation(L, yaw, 10 * math.pi):.5f} m")
    print(f"  L, spin with old radius : {calibrate_separation(L, yaw, 10 * math.pi, r_new / R):.5f} m")
    e = 0.01
    dth = e * 5.0 / L
    print(f"  1 % radius mismatch over 5 m: heading {math.degrees(dth):.1f} deg, "
          f"sideways {5.0 / dth * (1 - math.cos(dth)):.3f} m")
    print(f"  ratio from 0.10 m drift after 3 m: {radius_ratio(3.0, 0.10):.5f}")
    print(f"  1 deg start misalignment over 3 m: {3.0 * math.tan(math.radians(1)) * 1e3:.0f} mm sideways")
    good, bad = 4.8 / 5, 5 / 4.8
    print(f"  website example 5 m -> 4.8 m: factor {good:.4f}; inverted {bad:.4f} makes odometry read "
          f"{(bad / good - 1) * 100:.1f} % long (before: {(1 / good - 1) * 100:.1f} %)")


if __name__ == "__main__":
    main()
