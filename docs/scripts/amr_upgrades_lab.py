#!/usr/bin/env python3
"""Upgrades for a PROPOSED 4WD skid-steer version of repo A (the real robot has 2 driven wheels and a caster).

    python3 docs/scripts/amr_upgrades_lab.py                    # every table of docs/amr_research/01 (about 1 min)
    python3 docs/scripts/amr_upgrades_lab.py icr delay          # parts: icr delay late tune adaptive vo ablation
    python3 docs/scripts/amr_upgrades_lab.py bag my_run/        # identify the ICR parameters from a rosbag2

The plant is planar rigid-body dynamics with Coulomb friction under four wheels. Nothing here was measured on a
real robot. Frames: poses in `odom`, twists in `base_link` (x forward, y left, origin at the wheel centre). SI units.
Requires numpy; the part `bag` also needs `pip install rosbags`.
"""
import math
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import ch01_diff_drive as c1  # noqa: E402
import estimation_ekf2d as ekf  # noqa: E402
import planning_control as pc  # noqa: E402
from bench_metrics import ate, rpe  # noqa: E402
from manipulator_dls_ik import skid_steer_equilibrium  # noqa: E402
from trajectory_optimal_control import solve_qp  # noqa: E402

R, L = 0.055, 0.223                       # wheel radius and track of repo A (robot_config.h:3-4) [m]
B, MASS, COG = 0.16, 3.0, 0.01            # assumed wheelbase [m], mass [kg], centre of mass ahead of the centre [m]
MU, G = 0.6, 9.81                         # assumed rubber on tile
TICK = ekf.TICK
CHI2 = 13.8                               # 99.9 % point of chi-square with 2 degrees of freedom
SIDES = np.array([0, 1, 0, 1])            # wheel order fl, fr, rl, rr: 0 = left tread, 1 = right tread
WHEELS = [(sx * B / 2, sy * L / 2) for sx in (1, -1) for sy in (1, -1)]


def wheel_loads(cog=COG):
    """Static load of fl, fr, rl, rr [N] with the centre of mass `cog` ahead of the wheel centre."""
    return [MASS * G * (0.5 + s * cog / B) / 2 for s in (1, 1, -1, -1)]


LOADS = wheel_loads()


# --8<-- [start:plant]
class SkidPlant:
    """Rigid body on four wheels whose speeds follow the command with a first-order lag."""

    def __init__(self, dt=0.001, lag=0.08, v_s=0.02):
        self.dt, self.lag, self.v_s = dt, lag, v_s          # v_s: below this slip speed friction is linear [m/s]
        self.inertia = MASS * (0.26 ** 2 + 0.22 ** 2) / 12
        self.x = self.y = self.th = 0.0                     # base_link in odom
        self.v = self.vy = self.w = 0.0                     # twist of base_link
        self.u = [0.0, 0.0]                                 # tread speeds r * omega, left and right [m/s]
        self.travel = [0.0, 0.0]

    def step(self, ul, ur, grip=(1.0, 1.0, 1.0, 1.0), push=(0.0, 0.0, 0.0)):
        """One dt. grip scales mu under each wheel; push = external force (N, N) and moment (N m) at base_link."""
        a = self.dt / self.lag
        self.u[0] += a * (ul - self.u[0])
        self.u[1] += a * (ur - self.u[1])
        fx, fy, mz = push
        for i, (x, y) in enumerate(WHEELS):
            sx, sy = self.v - self.w * y - self.u[i & 1], self.vy + self.w * x      # slip of the contact patch
            f = -MU * grip[i] * LOADS[i] / math.sqrt(sx * sx + sy * sy + self.v_s ** 2)
            fx, fy, mz = fx + f * sx, fy + f * sy, mz + f * (x * sy - y * sx)
        mz -= COG * fy                                      # moment about the centre of mass
        wd = mz / self.inertia
        vyc = self.vy + self.w * COG                        # lateral speed of the centre of mass
        vd, vyd = fx / MASS + self.w * vyc, fy / MASS - self.w * self.v
        self.v += self.dt * vd
        self.w += self.dt * wd
        self.vy = vyc + self.dt * vyd - self.w * COG
        c, s = math.cos(self.th), math.sin(self.th)
        self.x += self.dt * (c * self.v - s * self.vy)
        self.y += self.dt * (s * self.v + c * self.vy)
        self.th += self.dt * self.w
        self.travel[0] += self.dt * self.u[0]
        self.travel[1] += self.dt * self.u[1]
# --8<-- [end:plant]


# --8<-- [start:icr]
def icr_matrix(yl, yr, xi):
    """[vx, vy, omega] = M @ [u_l, u_r] with tread speeds u = r * wheel rate (m/s) and ICR parameters in m."""
    return np.array([[-yr, yl], [xi, -xi], [-1.0, 1.0]]) / (yl - yr)


def move(pose, twist, dt):
    """Pose after dt at a constant body twist (vx, vy, omega): the exact SE(2) exponential."""
    x, y, th = pose
    vx, vy, w = twist
    a = w * dt
    s, c = (math.sin(a) / a, (1 - math.cos(a)) / a) if abs(a) > 1e-6 else (1.0, a / 2)
    dx, dy = dt * (s * vx - c * vy), dt * (c * vx + s * vy)
    return np.array([x + math.cos(th) * dx - math.sin(th) * dy, y + math.sin(th) * dx + math.cos(th) * dy, th + a])


def segments(poses, n):
    """Relative pose over windows of n samples, seen from the start of the window."""
    a, b = poses[:-n:n], poses[n::n]
    d, c, s = b[:, :2] - a[:, :2], np.cos(a[:, 2]), np.sin(a[:, 2])
    return np.column_stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1], b[:, 2] - a[:, 2]])


def fit_icr(tread, poses, dt, window=1.0, sigma=(0.003, 0.003, 0.0035), iters=8):
    """Gauss-Newton on (y_l, y_r, x_ICR). tread: (n, 2) speeds in m/s, poses: (n + 1, 3) from mocap or SLAM.

    Returns the parameters and their standard deviations. Every residual is a pose difference over `window`
    seconds, so no measured signal is ever differentiated.
    """
    n = round(window / dt)
    want = segments(poses, n)
    m = len(want)
    u = tread[:m * n].reshape(m, n, 2)

    def predict(p):
        out, M = np.zeros((m, 3)), icr_matrix(*p)
        for k in range(n):                                  # all windows in parallel
            vx, vy, w = M @ u[:, k].T
            mid = out[:, 2] + w * dt / 2
            c, s = np.cos(mid), np.sin(mid)
            out += dt * np.column_stack([c * vx - s * vy, s * vx + c * vy, w])
        return out

    w8 = 1 / (math.sqrt(2) * np.asarray(sigma))             # both ends of a window are noisy
    p = np.array([L / 2, -L / 2, 0.0])                      # start from the geometry: no slip
    for _ in range(iters):
        r = ((want - predict(p)) * w8).ravel()
        J = np.stack([((predict(p + h) - predict(p - h)) * w8).ravel() / 2e-5 for h in 1e-5 * np.eye(3)], axis=1)
        step, *_ = np.linalg.lstsq(J, r, rcond=None)
        p = p + step
    return p, np.sqrt(np.diag(np.linalg.inv(J.T @ J)) * max(1.0, r @ r / (r.size - 3)))
# --8<-- [end:icr]


# --8<-- [start:delay]
def fit_delay(enc_rate, gyro, dt, iters=6):
    """enc_rate(t) = k * gyro(t - tau) + c by linear least squares. Returns (k, tau [s], c / k).

    k is the slip factor chi when enc_rate uses the geometric track; -c / k is minus the gyro bias.
    tau > 0: the encoder sample arrives with an older content than its stamp says.
    """
    t = np.arange(len(gyro)) * dt
    tau = 0.0
    for _ in range(iters):
        g = np.interp(t - tau, t, gyro)
        A = np.column_stack([g, -np.gradient(g, dt), np.ones_like(g)])      # first order in the remaining delay
        k, kd, c = np.linalg.lstsq(A[5:-5], enc_rate[5:-5], rcond=None)[0]
        tau += kd / k
    return k, tau, -c / k
# --8<-- [end:delay]


ACC_BIAS, ACC_SIGMA = 0.15, 0.3            # assumed: 0.9 deg of tilt, chassis vibration per 20 ms mean [m/s^2]


def drive(profile, seed=0, dt=0.02, events=(), noise=0.003, gyro_bias=math.radians(0.8), tick=TICK,
          gyro_sigma=0.003, enc_delay=0.0):
    """Open loop on the plant. Returns a dict with truth, noisy poses, tread speeds from ticks and gyro samples."""
    rng = np.random.default_rng(seed)
    p = SkidPlant()
    n_sub = round(dt / p.dt)
    truth, enc, gyro, acc, mark = [(0.0, 0.0, 0.0)], [], [], [], []
    lag = [(0.0, 0.0)] * (1 + round(enc_delay / p.dt))
    last = np.zeros(2)
    for k, (ul, ur) in enumerate(profile):
        yaw0, v0, centri = p.th, p.v, 0.0
        grip, push = (1.0,) * 4, None
        for t0, t1, g, f in events:
            if t0 <= k * dt < t1:
                grip, push = g, f
        for _ in range(n_sub):
            p.step(ul, ur, grip, push(p) if push else (0.0, 0.0, 0.0))
            centri += p.w * p.vy / n_sub
            lag.append(tuple(p.travel))
            lag.pop(0)
        ticks = np.floor(np.array(lag[0]) / tick)
        enc.append((ticks - last) * tick / dt)
        last = ticks
        gyro.append((p.th - yaw0) / dt + gyro_bias + rng.normal(0, gyro_sigma))
        acc.append((p.v - v0) / dt - centri + ACC_BIAS + rng.normal(0, ACC_SIGMA))
        truth.append((p.x, p.y, p.th))
        mark.append(push is not None or grip != (1.0,) * 4)
    truth = np.array(truth)
    noisy = truth + rng.normal(0, 1, truth.shape) * (noise, noise, 0.0035)
    return dict(truth=truth, poses=noisy, enc=np.array(enc), gyro=np.array(gyro), acc=np.array(acc), slip=np.array(mark), dt=dt)


def treads(v, w, icr):
    """Tread speeds (left, right) that give the twist (v, w) for the ICR parameters."""
    return v - w * icr[0], v - w * icr[1]


def excitation(seed, seconds=60.0, dt=0.02, v=0.3, w=1.0):
    """Random piecewise-constant twists: enough curvature to separate the three parameters."""
    rng = np.random.default_rng(seed)
    out = []
    while len(out) < seconds / dt:
        vv, ww = rng.uniform(0.3, 1) * v, rng.choice([-1, 1]) * rng.uniform(0.3, 1) * w
        out += [treads(vv, ww, (1.5 * L / 2, -1.5 * L / 2))] * round(rng.uniform(1.0, 2.5) / dt)
    return np.array(out[:round(seconds / dt)])


def steady_icr(v=0.0, w=1.0, loads=LOADS):
    """ICR parameters of the pure Coulomb balance (no inertia): the value identification should approach."""
    ul, ur = treads(v, w, (0.17, -0.17))
    vx, vy, wz = skid_steer_equilibrium([ul / R, ur / R, ul / R, ur / R], WHEELS, loads, R)
    return np.array([(vx - ul) / wz, (vx - ur) / wz, -vy / wz])


def pmap(f, *args):
    """map over processes: every run is independent and seeded."""
    with ProcessPoolExecutor(4) as pool:
        return list(pool.map(f, *args))


def _icr_row(job):
    seconds, seed = job
    d = drive(excitation(seed, seconds), seed)
    return fit_icr(d["enc"], d["poses"], d["dt"])


def _delay_row(job):
    delay, seed = job
    d = drive(excitation(seed), seed, enc_delay=delay)
    return fit_delay((d["enc"][:, 1] - d["enc"][:, 0]) / L, d["gyro"], d["dt"])


def show_icr():
    print("centre of mass ahead of the wheel centre -> x_ICR and chi")
    for cog in (0.0, 0.005, 0.01, 0.02, 0.03):
        p = steady_icr(loads=wheel_loads(cog))
        print(f"  {1e3 * cog:4.0f} mm: x_ICR {1e3 * p[2]:5.1f} mm, chi {(p[0] - p[1]) / L:.3f}")
    print("steady ICR (y_l, y_r, x_ICR) in mm at different twists, Coulomb balance")
    for v, w in ((0.0, 0.3), (0.3, 0.3), (0.3, -1.0), (0.4, 2.0)):
        print(f"  v={v} w={w:+}: ", np.round(1e3 * steady_icr(v, w), 1), " chi = %.3f" % (np.ptp(steady_icr(v, w)[:2]) / L))
    print("dynamic plant, last second of a steady turn (adds centripetal force and tyre softness)")
    for v, w in ((0.0, 1.0), (0.3, 0.3), (0.3, 1.0), (0.4, 2.0)):
        p = SkidPlant()
        ul, ur = treads(v, w, steady_icr())
        for _ in range(3000):
            p.step(ul, ur)
        print(f"  v={v} w={w}: ", np.round(1e3 * np.array([(p.v - ul) / p.w, (p.v - ur) / p.w, -p.vy / p.w]), 1))
    spans, seeds = (20, 60, 120), range(6)
    out = pmap(_icr_row, [(t, k) for t in spans for k in seeds])
    for i, seconds in enumerate(spans):
        rows = np.array([o[0] for o in out[i * len(seeds):(i + 1) * len(seeds)]])
        sd = out[i * len(seeds)][1]
        print(f"fit from {seconds:3d} s: mean", np.round(1e3 * rows.mean(0), 1), " spread", np.round(1e3 * rows.std(0), 2),
              " predicted sd", np.round(1e3 * sd, 2))


def show_delay():
    delays, seeds = (0.0, 0.015, 0.040), range(6)
    out = np.array(pmap(_delay_row, [(t, k) for t in delays for k in seeds])).reshape(len(delays), len(seeds), 3)
    for delay, rows in zip(delays, out):
        m, s = rows.mean(0), rows.std(0)
        print(f"true delay {1e3 * delay:4.0f} ms: chi {m[0]:.3f} +- {s[0]:.3f}, tau {1e3 * m[1]:5.1f} +- {1e3 * s[1]:.1f} ms, "
              f"bias {math.degrees(m[2]):.2f} +- {math.degrees(s[2]):.2f} deg/s")


# --8<-- [start:adaptive]
class SkidEkf:
    """State [x, y, theta, v, b_g, s, b_a]: pose in odom, forward speed, gyro bias, relative error of (y_l - y_r),
    accelerometer bias (it also absorbs a constant tilt).

    The IMU drives the prediction, so heading has no lag and slip shows up as a jump of the innovation.
    mode: "plain" uses every encoder sample, "gate" drops outliers, "soft" inflates R but never drops,
    "adapt" drops outliers and keeps R inflated while the slip level (running mean of NIS / 2) stays high.
    """

    def __init__(self, icr, mode="adapt", bias=0.0, q_v=0.04, q_th=0.003, sigma_b=3e-4, sigma_s=0.05, sigma_a=0.2,
                 memory=0.2):
        self.icr, self.mode, self.memory, self.level = np.asarray(icr), mode, memory, 0.0
        self.x = np.array([0, 0, 0, 0, bias, 0.0, 0.0])
        self.P = np.diag([0, 0, 0, 0, sigma_b ** 2, sigma_s ** 2, sigma_a ** 2])
        self.q_v, self.q_th, self.w = q_v, q_th, 0.0

    def predict(self, wz, ax, dt):
        """wz, ax: mean gyro rate (rad/s) and forward specific force (m/s^2) over the last dt."""
        w = self.w = wz - self.x[4]
        lat = -self.icr[2]                                               # v_y = -x_ICR omega
        th, v = self.x[2] + w * dt / 2, self.x[3] + (ax - self.x[6] + w * w * lat) * dt / 2
        c, s = math.cos(th), math.sin(th)
        dx, dy = dt * (c * v - s * lat * w), dt * (s * v + c * lat * w)
        self.x[:4] += dx, dy, w * dt, (ax - self.x[6] + w * w * lat) * dt
        F = np.eye(7)
        F[0, 2:5] = -dy, dt * c, dt * s * lat                            # d omega / d b_g = -1
        F[1, 2:5] = dx, dt * s, -dt * c * lat
        F[2, 4] = F[3, 6] = -dt
        self.P = F @ self.P @ F.T + np.diag([0, 0, (self.q_th * dt) ** 2, self.q_v ** 2 * dt, 1e-8 * dt, 0, 1e-4 * dt])

    def _correct(self, z, h, H, Rn, use):
        """use(NIS) -> factor on Rn, or None to skip the measurement."""
        nu, HPH = z - h, H @ self.P @ H.T
        nis = nu @ np.linalg.solve(HPH + Rn, nu)
        self.log = (nis, nis + math.log(np.linalg.det(2 * math.pi * (HPH + Rn))))      # NIS, -2 log likelihood
        kappa = use(nis)
        if kappa is None:
            return False
        K = np.linalg.solve(HPH + kappa * Rn, H @ self.P).T
        A = np.eye(7) - K @ H
        self.x, self.P = self.x + K @ nu, A @ self.P @ A.T + kappa * K @ Rn @ K.T
        return True

    def tread(self, u, Rn):
        """u = (u_l, u_r) in m/s: h(x) = v - (1 + s) omega (y_l, y_r)."""
        y = self.icr[:2]
        H = np.zeros((2, 7))
        H[:, 3], H[:, 4], H[:, 5] = 1.0, (1 + self.x[5]) * y, -self.w * y

        def use(nis):
            if self.mode == "plain":
                return 1.0
            if self.mode == "gate":
                return 1.0 if nis <= CHI2 else None
            self.level += self.memory * (min(nis, 100.0) / 2 - self.level)   # slip level: near 1 when healthy
            if self.mode == "soft":                                      # never drop, only trust less
                return max(1.0, nis / CHI2, self.level / 2) ** 2
            return max(1.0, self.level / 2) ** 2 if nis <= CHI2 else None
        return self._correct(u, self.x[3] - (1 + self.x[5]) * self.w * y, H, Rn, use)

    def speed(self, v, sigma):
        """Independent forward speed, for example LiDAR odometry over one scan interval."""
        H = np.zeros((1, 7))
        H[0, 3] = 1.0
        return self._correct(np.array([v]), self.x[3:4], H, np.array([[sigma ** 2]]), lambda nis: 1.0)
# --8<-- [end:adaptive]


# --8<-- [start:noise]
def tread_noise(u, icr, dt, k=1e-5, eps_v=0.01, eps_w=0.10):
    """R of the tread speeds: rolling noise k |d| and tick quantization per side, plus the error of the ICR model.

    The model error is common to both sides: eps_v of v along (1, 1), eps_w of omega along (y_l, y_r).
    """
    v, _, w = icr_matrix(*icr) @ u
    y = np.asarray(icr[:2])
    return (np.diag((k * np.abs(u) * dt + TICK ** 2 / 6) / dt ** 2)
            + (eps_v * v) ** 2 * np.ones((2, 2)) + (eps_w * w) ** 2 * np.outer(y, y))
# --8<-- [end:noise]


def snag(p):
    """The front left corner drags on a carpet edge: a force against the motion of that corner."""
    x, y, c = 0.13, 0.11, 150.0
    fx, fy = -c * (p.v - p.w * y), -c * (p.vy + p.w * x)
    return fx, fy, x * fy - y * fx


WET = (0.15, 1.0, 0.15, 1.0)                                # left wheels on a wet strip
EVENTS = ((12.0, 13.0, (1.0,) * 4, snag), (24.0, 27.0, WET, None), (38.0, 39.0, (1.0,) * 4, snag),
          (48.0, 52.0, (1.0,) * 4, snag))


LIDAR_SIGMA = 0.05                                          # assumed scan matching: 5 mm per 0.1 s [m/s]


# --8<-- [start:odometers]
class Odometer:
    """Pose from tread speeds and gyro. kind: euler (encoders only), imu (rk2 + gyro heading), icr, ekf."""

    def __init__(self, kind, icr, bias=0.0, mode="adapt"):
        self.kind, self.bias = kind, bias
        self.icr = np.array([L / 2, -L / 2, 0.0]) if kind in ("euler", "imu") else np.asarray(icr)
        self.M, self.pose = icr_matrix(*self.icr), np.zeros(3)
        self.f = SkidEkf(self.icr, mode, bias) if kind == "ekf" else None

    def update(self, u, wz, ax, dt, lidar=None):
        if self.f:
            self.f.predict(wz, ax, dt)
            self.f.tread(u, tread_noise(u, self.icr, dt))
            if lidar is not None:
                self.f.speed(lidar, LIDAR_SIGMA)
            self.pose = self.f.x[:3].copy()
            return self.pose
        vx, vy, w = self.M @ u
        if self.kind == "euler":
            c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
            self.pose = self.pose + dt * np.array([c * vx, s * vx, w])
        else:
            w = wz - self.bias                              # the gyro replaces the encoder yaw rate
            vy = -self.icr[2] * w
            self.pose = move(self.pose, (vx, vy, w), dt)
        return self.pose
# --8<-- [end:odometers]


def run_estimators(job):
    """One 60 s excitation with slip events, every estimator on the same data."""
    seed, icr, events, methods = job
    d = drive(excitation(seed), seed, events=events, gyro_bias=0.0)
    return score(d, seed, icr, methods)


def score(d, seed, icr, methods):
    rng = np.random.default_rng(100 + seed)
    bias = math.radians(0.8)
    residual = rng.normal(0, 0.003 / math.sqrt(100))        # left after averaging 2 s at rest
    rel = segments(d["truth"], 5)                           # LiDAR odometry: motion over 0.1 s, at 10 Hz
    scan = rel[:, 0] / (5 * d["dt"]) + rng.normal(0, LIDAR_SIGMA, len(rel))
    out = {}
    for name, (kind, mode, lidar) in methods.items():
        o, est = Odometer(kind, icr, bias + residual, mode), [np.zeros(3)]
        for k, (u, g, a) in enumerate(zip(d["enc"], d["gyro"], d["acc"])):
            est.append(o.update(u, g + bias, a, d["dt"], scan[k // 5] if lidar and k % 5 == 4 and k // 5 < len(scan) else None))
        est = np.array(est)
        e, a = rpe(d["truth"], est)
        out[name] = (ate(d["truth"], est), e, math.degrees(a), math.degrees(abs(est[-1, 2] - d["truth"][-1, 2])))
    return out


METHODS = {"Euler, geometric L": ("euler", "", 0), "+ RK2, gyro": ("imu", "", 0), "+ ICR": ("icr", "", 0),
           "EKF, no gate": ("ekf", "plain", 0), "EKF, soft only": ("ekf", "soft", 0), "EKF, gate": ("ekf", "gate", 0),
           "EKF, gate + level": ("ekf", "adapt", 0), "EKF, gate, LiDAR": ("ekf", "gate", 1),
           "EKF, gate + level, LiDAR": ("ekf", "adapt", 1)}


def _tune_row(job):
    q_v, eps_w, seed = job
    d = drive(excitation(seed, 30.0), seed, gyro_bias=0.0)
    f, log = SkidEkf(ICR, "plain", q_v=q_v), []
    for u, g, a in zip(d["enc"], d["gyro"], d["acc"]):
        f.predict(g, a, d["dt"])
        f.tread(u, tread_noise(u, f.icr, d["dt"], eps_w=eps_w))
        log.append(f.log)
    return np.mean(log[50:], 0)


def show_tune():
    grid = [(q, 0.10) for q in (0.01, 0.02, 0.04, 0.08, 0.16, 0.8)] + [(0.04, e) for e in (0.02, 0.05, 0.20)]
    seeds = range(4)
    out = np.array(pmap(_tune_row, [(*g, s) for g in grid for s in seeds])).reshape(len(grid), len(seeds), 2).mean(1)
    for (q, e), (nis, nll) in zip(grid, out):
        print(f"  q_v {q:4.2f}, eps_w {e:4.2f}: mean NIS {nis:5.2f} (2 expected), -2 log likelihood per sample {nll:6.2f}")


def _late_row(job):
    """A filter that gets encoder samples `delay` too old. shift: how many samples the IMU stream is held back."""
    delay, shift, seed = job
    d = drive(excitation(seed), seed, gyro_bias=0.0, enc_delay=delay)
    f, out, dropped = SkidEkf(ICR, "gate"), [np.zeros(3)], 0
    for k in range(shift, len(d["enc"])):
        f.predict(d["gyro"][k - shift], d["acc"][k - shift], d["dt"])
        dropped += not f.tread(d["enc"][k], tread_noise(d["enc"][k], f.icr, d["dt"]))
        out.append(f.x[:3].copy())
    est = np.array(out)
    return ate(d["truth"][:len(est)], est), dropped / len(est)


def show_late():
    seeds, cases = range(4), ((0.0, 0), (0.040, 0), (0.040, 2))
    out = np.array(pmap(_late_row, [(*c, k) for c in cases for k in seeds])).reshape(len(cases), len(seeds), 2).mean(1)
    for (delay, shift), (e, drop) in zip(cases, out):
        print(f"  encoder {1e3 * delay:2.0f} ms late, IMU held back {20 * shift} ms: ATE {1e3 * e:4.0f} mm, encoder samples dropped {drop:.1%}")


def show_adaptive(seeds=6):
    icr = fitted_icr()
    for title, events in (("normal driving", ()), ("4 slip events", EVENTS)):
        rows = pmap(run_estimators, [(s, icr, events, METHODS) for s in range(seeds)])
        print(f"-- {title}: ATE (mm), RPE over 1 m (mm, deg), final heading error (deg), mean of {seeds} seeds")
        for name in METHODS:
            m = np.mean([r[name] for r in rows], 0)
            print(f"  {name:24s} {1e3 * m[0]:7.0f} {1e3 * m[1]:7.1f} {m[2]:6.2f} {m[3]:7.1f}")


def fitted_icr():
    d = drive(excitation(99), 99)
    return fit_icr(d["enc"], d["poses"], d["dt"])[0]


# --8<-- [start:nmpc]
class TreadMpc:
    """Path tracking NMPC on SE(2). Input u, body twist = M u, driven surface speeds = E u (m/s).

    Skid-steer: M = icr_matrix(...) and E = 1, so "no wheel above its limit" is a plain box.
    Mecanum: the twist is the input, M = 1 and E = r J (4 x 3), so the four wheels can never contradict each other.
    """

    def __init__(self, M, u_max, a_max, v_ref, N=15, T=0.1, q=(40.0, 40.0, 4.0), r=0.02, rd=0.4, sweeps=2, E=None):
        self.M, self.N, self.T, self.m, self.sweeps = np.asarray(M), N, T, M.shape[1], sweeps
        self.E = np.eye(self.m) if E is None else np.asarray(E)
        self.u_max, self.du, self.v_ref = u_max, a_max * T, v_ref
        n = N * self.m
        self.D = np.eye(n) - np.eye(n, k=-self.m)               # u_k - u_(k-1)
        self.wheels = np.kron(np.eye(N), self.E)
        self.G = np.vstack([self.wheels, self.wheels @ self.D])
        self.wq = np.sqrt(np.tile(q, N))
        self.Hu = r * np.eye(n) + rd * self.D.T @ self.D
        self.r, self.rd = r, rd
        self.u = np.zeros((N, self.m))

    def rollout(self, pose, u):
        """Poses after each step and their derivative with respect to all inputs."""
        x, S, out, jac = np.array(pose, float), np.zeros((3, self.N * self.m)), [], []
        for k in range(self.N):
            tw = self.M @ u[k]
            c, s = math.cos(x[2] + tw[2] * self.T / 2), math.sin(x[2] + tw[2] * self.T / 2)
            rot = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
            d = rot @ tw * self.T
            turn = np.array([-d[1], d[0], 0.0])                  # effect of a heading change on this step
            B = self.T * rot @ self.M + np.outer(turn, self.M[2]) * self.T / 2
            S = S + np.outer(turn, S[2])
            S[:, k * self.m:(k + 1) * self.m] += B
            x = x + d
            out.append(x)
            jac.append(S)
        return np.array(out), np.vstack(jac)

    def __call__(self, pose, u_now, ref):
        """ref: (N, 3) poses to reach after 1..N steps. Returns the first input."""
        for _ in range(self.sweeps):
            x, S = self.rollout(pose, self.u)
            e = x - ref
            e[:, 2] = (e[:, 2] + math.pi) % (2 * math.pi) - math.pi
            W, u0 = self.wq[:, None] * S, np.r_[u_now, np.zeros((self.N - 1) * self.m)]
            step0 = self.D @ self.u.ravel() - u0                 # increments of the current plan
            H = W.T @ W + self.Hu
            g = W.T @ (self.wq * e.ravel()) + self.r * self.u.ravel() + self.rd * self.D.T @ step0
            now, inc = self.wheels @ self.u.ravel(), self.wheels @ step0
            lo, hi = np.r_[-self.u_max - now, -self.du - inc], np.r_[self.u_max - now, self.du - inc]
            z, _ = solve_qp(H, g, self.G, lo, hi, rho=1.0, iters=150, eps=1e-4)
            self.u = self.u + z.reshape(self.N, self.m)
            peak = np.abs(self.u @ self.E.T).max(1, keepdims=True)       # remove the last bit of solver tolerance
            self.u *= np.minimum(1.0, self.u_max / np.maximum(peak, 1e-9))
        out = self.u[0].copy()
        self.u = np.vstack([self.u[1:], self.u[-1:]])
        return out


def reference(path, s, pose, v_ref, N, T, k0):
    """Reference poses along the path from the point nearest to `pose`; s = arc length of the path points."""
    near = k0 + int(np.hypot(*(path[k0:k0 + 80, :2] - pose[:2]).T).argmin())
    at = np.minimum(s[near] + v_ref * T * np.arange(1, N + 1), s[-1])
    return np.column_stack([np.interp(at, s, path[:, i]) for i in range(3)]), near
# --8<-- [end:nmpc]


def rounded(points, radius=0.3, step=0.02):
    """Polyline with circular corners. Returns (n, 3): x, y, heading (unwrapped)."""
    pts, out = np.asarray(points, float), []
    a = pts[0]
    for p, q in zip(pts[1:-1], pts[2:]):
        d1, d2 = (p - a) / np.linalg.norm(p - a), (q - p) / np.linalg.norm(q - p)
        turn = math.atan2(d1[0] * d2[1] - d1[1] * d2[0], d1 @ d2)
        cut = radius * math.tan(abs(turn) / 2)
        s, e = p - cut * d1, p + cut * d2
        n = np.array([-d1[1], d1[0]]) * math.copysign(1, turn)
        out.append(np.linspace(a, s, max(2, int(np.linalg.norm(s - a) / step)), endpoint=False))
        phi = np.linspace(0, turn, max(3, int(abs(turn) * radius / step)), endpoint=False)[:, None]
        r0 = -n * radius
        out.append(s + n * radius + np.cos(phi) * r0 + np.sin(phi) * np.array([-r0[1], r0[0]]))
        a = e
    out.append(np.linspace(a, pts[-1], int(np.linalg.norm(pts[-1] - a) / step) + 1))
    xy = np.vstack(out)
    d = np.gradient(xy, axis=0)
    return np.column_stack([xy, np.unwrap(np.arctan2(d[:, 1], d[:, 0]))])


COURSE = rounded([(0, 0), (2.4, 0), (2.4, 1.6), (0.6, 1.6), (0.6, 0.6), (-1.0, 0.6), (-1.0, 2.6), (3.2, 2.6)])
LIM = dict(v=0.30, w=1.5, av=0.8, aw=4.0, dv=1.0, dw=4.0)
RPP = dict(v_max=0.30, l_min=0.25, l_max=0.6, lookahead_time=1.2, r_min=0.4, v_reg_min=0.10, approach_dist=0.3,
           v_approach=0.05)
TREAD_MAX, TREAD_ACC = R * 10.0, 1.2                        # motor model of chapter 2; m/s, m/s^2


def closed_loop(job):
    """Drive COURSE with one odometer and one controller. The controller only sees the estimated pose."""
    kind, ctrl, seed, events = job
    rng, p, dt = np.random.default_rng(seed), SkidPlant(), 0.02
    icr = np.array(ICR) if kind in ("icr", "ekf") else np.array([L / 2, -L / 2, 0.0])
    if kind == "spin":                                      # one constant from one spin on the spot
        kind, icr = "euler*", np.array([ICR[0], ICR[1], 0.0])
    bias, residual = math.radians(0.8), rng.normal(0, 3e-4)
    odo = Odometer("euler" if kind == "euler*" else kind, icr, bias + residual)
    if kind == "euler*":
        odo.icr, odo.M = icr, icr_matrix(*icr)
    path = COURSE
    s = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(path[:, :2], axis=0).T))])
    mppi = pc.Mppi(LIM, steps=20, batch=600, std=(0.1, 0.5), w_path=60.0, w_progress=20.0, seed=seed)
    mpc = TreadMpc(icr_matrix(*icr), TREAD_MAX, TREAD_ACC, LIM["v"])
    est, last, cmd, u, near, clock, calls = np.zeros(3), np.zeros(2), (0.0, 0.0), np.zeros(2), 0, 0.0, 0
    truth, ests = [(0.0, 0.0, 0.0)], [est]
    for k in range(int(90 / dt)):
        if k % 5 == 0:                                      # controller at 10 Hz
            t0 = time.perf_counter()
            twist = icr_matrix(*icr) @ u
            near += int(np.hypot(*(path[near:near + 50, :2] - est[:2]).T).argmin())
            if ctrl == "nmpc":
                ref, _ = reference(path, s, est, LIM["v"], mpc.N, mpc.T, near)
                u = mpc(est, u, ref)
            else:
                if ctrl == "rpp":
                    want = pc.regulated_pure_pursuit(pc.body_frame(est, path[near:]), twist[0], RPP)
                else:
                    want = mppi(est, (twist[0], twist[2]), path[near:near + 60], lambda x, y: np.full(np.shape(x), 9.0))
                cmd = pc.smoother_step(cmd, want, 0.1, LIM)
                u = np.array(treads(*cmd, icr))
                u *= min(1.0, TREAD_MAX / max(np.abs(u).max(), 1e-9))
            clock, calls = clock + time.perf_counter() - t0, calls + 1
        grip, push, yaw0, v0, centri = (1.0,) * 4, None, p.th, p.v, 0.0
        for a, b, g, f in events:
            if a <= k * dt < b:
                grip, push = g, f
        for _ in range(20):
            p.step(u[0], u[1], grip, push(p) if push else (0.0, 0.0, 0.0))
            centri += p.w * p.vy / 20
        ticks = np.floor(np.array(p.travel) / TICK)
        gyro = (p.th - yaw0) / dt + bias + rng.normal(0, 0.003)
        acc = (p.v - v0) / dt - centri + ACC_BIAS + rng.normal(0, ACC_SIGMA)
        est = odo.update((ticks - last) * TICK / dt, gyro, acc, dt)
        last = ticks
        truth.append((p.x, p.y, p.th))
        ests.append(est)
        if near > len(path) - 40 and np.hypot(*(est[:2] - path[-1, :2])) < 0.08:
            break
    truth, ests = np.array(truth), np.array(ests)
    off = np.array([np.hypot(*(path[:, :2] - q[:2]).T).min() for q in truth[::5]])
    return (ate(truth, ests), rpe(truth, ests)[0], float(np.sqrt((off ** 2).mean())), float(off.max()),
            float(np.hypot(*(truth[-1, :2] - path[-1, :2]))), k * dt, 1e3 * clock / calls)


ICR = (0.1604, -0.1603, 0.0322)                             # output of the part `icr` (60 s of data)
CASES = [("Baseline: Euler, geometric L, RPP", "euler", "rpp"), ("Baseline + one spin (chi)", "spin", "rpp"),
         ("+ RK2, gyro", "imu", "rpp"), ("+ slip ICR", "icr", "rpp"), ("+ adaptive EKF", "ekf", "rpp"),
         ("+ MPPI", "ekf", "mppi"), ("+ NMPC (instead of MPPI)", "ekf", "nmpc")]
SLIPS = ((9.0, 10.0, (1.0,) * 4, snag), (20.0, 23.0, WET, None), (33.0, 35.0, (1.0,) * 4, snag))


def show_ablation(seeds=6):
    for title, events in (("normal floor", ()), ("3 slip events", SLIPS)):
        out = np.array(pmap(closed_loop, [(o, c, k, events) for _, o, c in CASES for k in range(seeds)]))
        out = out.reshape(len(CASES), seeds, -1)
        print(f"-- {title}: ATE, RPE 1 m, tracking RMSE, worst offset, goal error (mm), time (s), controller (ms)")
        for (name, _, _), rows in zip(CASES, out):
            m, sd = rows.mean(0), rows.std(0)
            print(f"  {name:34s}" + "".join(f"{1e3 * m[i]:7.0f}" + (f" +-{1e3 * sd[i]:3.0f}" if i in (0, 2) else "") for i in range(5))
                  + f"{m[5]:7.1f}{m[6]:7.2f}")


# --8<-- [start:vo]
def time_to_collision(p, v_rel, reach):
    """First t >= 0 at which |p - t v_rel| = reach, or inf. p: obstacle seen from the robot [m],
    v_rel = v_robot - v_obstacle [m/s], reach: sum of both radii [m]. All in the same frame."""
    a, b, c = v_rel @ v_rel, p @ v_rel, p @ p - reach ** 2
    if c <= 0:
        return 0.0
    disc = b * b - a * c
    return math.inf if b <= 0 or disc < 0 else c / (b + math.sqrt(disc))      # stable form of (b - sqrt) / a


def moving_clearance(centre, vel, radius, dt):
    """Distance field for sampled trajectories: column k of the samples is the time (k + 1) dt."""
    def d(x, y):
        t = dt * np.arange(1, np.shape(x)[-1] + 1)
        return np.hypot(x - centre[0] - vel[0] * t, y - centre[1] - vel[1] * t) - radius
    return d
# --8<-- [end:vo]


def crossing(job):
    """A person crosses the path of the robot. aware: the controller extrapolates the measured velocity."""
    aware, offset, seed = job
    lim, dt, robot, person = LIM, 0.02, 0.18, 0.20
    path = np.column_stack([np.linspace(0, 4, 201), np.zeros(201), np.zeros(201)])
    ped, vel = np.array([1.8, -4.8 + offset]), np.array([0.0, 0.8])
    mppi = pc.Mppi(lim, steps=25, batch=600, std=(0.1, 0.5), w_path=10.0, seed=seed)
    pose, twist, cmd, gap, t = np.zeros(3), np.zeros(2), (0.0, 0.0), math.inf, 0.0
    while pose[0] < 3.8 and t < 40:
        if round(t / dt) % 5 == 0:
            near = int(np.abs(path[:, 0] - pose[0]).argmin())
            field = moving_clearance(ped, vel if aware else (0.0, 0.0), person, 0.1)
            cmd = pc.smoother_step(cmd, mppi(pose, twist, path[near:near + 60], field, robot=robot + 0.05), 0.1, lim)
        twist += (np.array(cmd) - twist) * dt / 0.1
        pose = move(pose, (twist[0], 0.0, twist[1]), dt)
        ped, t = ped + vel * dt, t + dt
        gap = min(gap, float(np.hypot(*(ped - pose[:2]))) - robot - person)
    return gap, t


def show_vo():
    offsets = np.linspace(-0.6, 0.6, 9)
    for aware in (False, True):
        out = np.array(pmap(crossing, [(aware, o, k) for k in range(2) for o in offsets]))
        print(f"  predicted motion {str(aware):5s}: smallest gap {1e3 * out[:, 0].min():5.0f} mm, contacts "
              f"{(out[:, 0] < 0).sum()}/{len(out)}, mean time {out[:, 1].mean():.1f} s")


# --8<-- [start:bag]
def read_bag(folder, pose_topic="/ground_truth/odom", joint_topic="/joint_states",
             joints=("left_wheel_joint", "right_wheel_joint"), dt=0.02):
    """Tread speeds and poses of a rosbag2 on one uniform clock (header stamps, not receive times).

    pose_topic: nav_msgs/Odometry from motion capture, or from SLAM with the map frozen.
    """
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore
    wheel, pose = [], []
    with AnyReader([Path(folder)], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as reader:
        wanted = [c for c in reader.connections if c.topic in (pose_topic, joint_topic)]
        for connection, _, raw in reader.messages(connections=wanted):
            msg = reader.deserialize(raw, connection.msgtype)
            t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
            if connection.topic == joint_topic:
                wheel.append((t, *(msg.position[msg.name.index(j)] for j in joints)))
            else:
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                pose.append((t, p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))))
    wheel, pose = np.array(sorted(wheel)), np.array(sorted(pose))
    pose[:, 3] = np.unwrap(pose[:, 3])
    t = np.arange(max(wheel[0, 0], pose[0, 0]), min(wheel[-1, 0], pose[-1, 0]), dt)
    angle = np.column_stack([np.interp(t, wheel[:, 0], wheel[:, k]) for k in (1, 2)])
    return R * np.diff(angle, axis=0) / dt, np.column_stack([np.interp(t, pose[:, 0], pose[:, k]) for k in (1, 2, 3)]), dt
# --8<-- [end:bag]


def show_bag(folder):
    p, sd = fit_icr(*read_bag(folder))
    print(f"  y_l {1e3 * p[0]:.1f} +- {1e3 * sd[0]:.1f}, y_r {1e3 * p[1]:.1f} +- {1e3 * sd[1]:.1f}, "
          f"x_ICR {1e3 * p[2]:.1f} +- {1e3 * sd[2]:.1f} mm, effective track {1e3 * (p[0] - p[1]):.1f} mm = {(p[0] - p[1]) / L:.3f} L")


PARTS = dict(icr=show_icr, delay=show_delay, late=show_late, tune=show_tune, adaptive=show_adaptive, vo=show_vo, ablation=show_ablation)


def main(argv):
    if argv[:1] == ["bag"]:
        return show_bag(argv[1])
    for name in argv or PARTS:
        print(f"== {name}")
        PARTS[name]()


if __name__ == "__main__":
    main(sys.argv[1:])
