#!/usr/bin/env python3
"""Chapter 13 and lesson 14.1: Kalman filters, IMU attitude filters, integration error and scan matching.

Run from the repo root to print every number used in the chapter (about 40 s):
    python3 docs/scripts/estimation_ekf2d.py
    python3 docs/scripts/estimation_ekf2d.py ekf      # one section: gauss kf ekf ukf eskf imu rk cov icp cost
Main demo: a 2D EKF that fuses wheel encoders and a gyro, against pure dead reckoning.
Units are SI (m, rad, s). Frames: pose in `odom`, twist, gyro and accelerometer in the body frame.
Quaternions are [x, y, z, w]. Requires numpy.
"""
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import diff_drive as c1  # noqa: E402
import lidar_scan as c3  # noqa: E402
from se3_quaternion_slerp import exp_so3, hat, log_so3, quat_integrate, quat_mul  # noqa: E402

G = 9.81                         # gravity [m/s^2]
TICK = 2 * math.pi * c1.R / c1.TICKS_PER_REV          # wheel travel per encoder tick, repo A [m]


# --8<-- [start:gauss]
def numeric_jacobian(f, x, h=1e-6):
    """Central differences, one column per input."""
    x = np.asarray(x, float)
    cols = [(np.atleast_1d(f(x + h * e)) - np.atleast_1d(f(x - h * e))) / (2 * h) for e in np.eye(len(x))]
    return np.stack(cols, axis=1)


def propagate_linear(f, x, P):
    """First-order propagation of N(x, P) through y = f(x): mean f(x), covariance J P J^T."""
    J = numeric_jacobian(f, x)
    return np.atleast_1d(f(np.asarray(x, float))), J @ P @ J.T
# --8<-- [end:gauss]


# --8<-- [start:kf]
def kf_predict(x, P, F, Q, u=0.0):
    return F @ x + u, F @ P @ F.T + Q


def kf_update(x, P, z, H, R, joseph=True):
    """Return x+, P+, innovation and NIS. joseph=False uses the short form (I - K H) P."""
    nu = z - H @ x                                   # innovation
    S = H @ P @ H.T + R                              # its covariance
    K = np.linalg.solve(S, H @ P).T                  # K = P H^T S^-1 (S and P are symmetric)
    A = np.eye(len(x), dtype=P.dtype) - K @ H
    P = A @ P @ A.T + K @ R @ K.T if joseph else A @ P
    return x + K @ nu, P, nu, float(nu @ np.linalg.solve(S, nu))
# --8<-- [end:kf]


# --8<-- [start:twistcov]
def twist_covariance(dl, dr, dt, k, tick=TICK, l=c1.L, eps_v=0.0, eps_w=0.0):
    """2x2 covariance of the encoder twist (v, w).

    k [m]: slip noise, Var(dl) = k |dl| (chapter 7). tick [m]: quantization, tick^2/6 per difference.
    eps_v, eps_w: relative scale errors (wheel radius, wheel separation), added as if they were noise.
    """
    sl, sr = k * abs(dl) + tick ** 2 / 6, k * abs(dr) + tick ** 2 / 6
    J = np.array([[0.5, 0.5], [-1 / l, 1 / l]]) / dt                       # (dl, dr) -> (v, w)
    v, w = J @ (dl, dr)
    return J @ np.diag([sl, sr]) @ J.T + np.diag([(eps_v * v) ** 2, (eps_w * w) ** 2])
# --8<-- [end:twistcov]


# --8<-- [start:ekf]
class Ekf2D:
    """State [x, y, theta, v, w, b, s]: pose in odom, body twist, gyro bias, encoder yaw-rate scale error.

    sigma_s0 = 0 removes s: with zero variance and zero process noise no measurement can move it.
    """

    def __init__(self, q_v=0.12, q_w=0.4, q_b=1e-4, sigma_b0=math.radians(2), sigma_s0=0.05):
        self.x = np.zeros(7)
        self.P = np.diag([0, 0, 0, 0, 0, sigma_b0 ** 2, sigma_s0 ** 2])
        self.q = np.array([0, 0, 0, q_v ** 2, q_w ** 2, q_b ** 2, 0])       # variance per second

    def predict(self, dt):
        x, y, th, v, w, b, s = self.x
        ds, beta = v * dt, th + 0.5 * w * dt
        c, sn = math.cos(beta), math.sin(beta)
        self.x = np.array([x + ds * c, y + ds * sn, th + w * dt, v, w, b, s])
        F = np.eye(7)
        F[0, 2:5] = -ds * sn, dt * c, -0.5 * dt * ds * sn
        F[1, 2:5] = ds * c, dt * sn, 0.5 * dt * ds * c
        F[2, 4] = dt
        self.P = F @ self.P @ F.T + np.diag(self.q * dt)

    def _update(self, z, h, H, R, gate=math.inf):
        """z = h(x) + noise, H = dh/dx. Skipped when the squared Mahalanobis distance exceeds the gate."""
        S, nu = H @ self.P @ H.T + R, z - h
        nis = float(nu @ np.linalg.solve(S, nu))
        if nis > gate:
            return False
        dx, self.P, _, _ = kf_update(np.zeros(7), self.P, nu, H, R)         # Joseph form
        self.x = self.x + dx
        return True

    def gyro(self, wz, sigma):
        """The gyro reads the true rate plus its bias: h(x) = w + b."""
        H = np.array([[0, 0, 0, 0, 1.0, 1.0, 0]])
        return self._update(np.array([wz]), H @ self.x, H, np.array([[sigma ** 2]]))

    def encoder(self, v, w, R, gate=math.inf):
        """h(x) = (v, (1 + s) w): a wrong wheel separation scales the encoder yaw rate."""
        H = np.zeros((2, 7))
        H[0, 3], H[1, 4], H[1, 6] = 1.0, 1.0 + self.x[6], self.x[4]
        h = np.array([self.x[3], (1.0 + self.x[6]) * self.x[4]])
        return self._update(np.array([v, w]), h, H, R, gate)

    def standstill(self, sigma=1e-3):
        """No tick for a while: v = w = 0, so the gyro reads its own bias. Says nothing about s."""
        H = np.eye(2, 7, 3)
        return self._update(np.zeros(2), H @ self.x, H, sigma ** 2 * np.eye(2))
# --8<-- [end:ekf]


# --8<-- [start:simulate]
def simulate(seed=0, laps=3, l_true=0.229, bias=math.radians(0.8), slip=True, dt=0.02, k=1e-5,
             sigma_g=0.003):
    """Repo A geometry on 1.2 m x 1.2 m square laps. Returns true poses, encoder travel and gyro samples."""
    rng = np.random.default_rng(seed)
    profile = [(0.0, 0.0, 3.0)] + laps * 4 * [(0.2, 0.0, 6.0), (0.0, 0.6, math.pi / 2 / 0.6)]
    cmd = np.concatenate([np.tile((v, w), (round(t / dt), 1)) for v, w, t in profile])
    v = w = 0.0
    pose, frac = np.zeros(3), np.zeros(2)            # frac: wheel travel not yet counted as a full tick
    truth, enc, gyro = [pose], [], []
    t_slip = 3.0 + 1.5 * 6.0 + math.pi / 2 / 0.6     # middle of the second straight
    b = bias
    for i, (vc, wc) in enumerate(cmd):
        v += np.clip(vc - v, -0.8 * dt, 0.8 * dt)    # acceleration limits of nav2_params.yaml
        w += np.clip(wc - w, -2.0 * dt, 2.0 * dt)
        true = np.array([v - w * l_true / 2, v + w * l_true / 2]) * dt
        pose = np.array([*c1.odom_step(pose, *true, l_true)[:2], pose[2] + w * dt])
        roll = true + rng.normal(0, np.sqrt(k * np.abs(true)))
        if slip and t_slip <= i * dt < t_slip + 0.5:
            roll[1] += 0.3 * dt                      # right wheel spins 0.3 m/s too fast for 0.5 s
        frac += roll
        ticks = np.floor(frac / TICK)
        frac -= ticks * TICK
        b += rng.normal(0, 1e-4 * math.sqrt(dt))
        truth.append(pose)
        enc.append(ticks * TICK)
        gyro.append(w + b + rng.normal(0, sigma_g))
    return np.array(truth), np.array(enc), np.array(gyro)
# --8<-- [end:simulate]


# --8<-- [start:fuse]
def dead_reckoning(enc, gyro=None, dt=0.02):
    """Wheel odometry of chapter 7; with `gyro`, its raw rate replaces the encoder heading."""
    pose, out = (0.0, 0.0, 0.0), [np.zeros(3)]
    for i, (dl, dr) in enumerate(enc):
        if gyro is not None:                         # same distance, heading change from the gyro
            ds, half = (dl + dr) / 2, gyro[i] * dt * c1.L / 2
            dl, dr = ds - half, ds + half
        th = out[-1][2] + (dr - dl) / c1.L           # keep the heading unwrapped for the error plots
        pose = c1.odom_step(pose, dl, dr)
        out.append(np.array([pose[0], pose[1], th]))
    return np.array(out)


def run_ekf(enc, gyro, dt=0.02, k=1e-5, sigma_g=0.003, gate=13.8, scale=True, still=True):
    """gate = 13.8 is the 99.9 % point of chi-square with 2 degrees of freedom."""
    f = Ekf2D(sigma_s0=0.05 if scale else 0.0)
    out, cov, rejected, quiet = [f.x], [f.P[:3, :3]], 0, 0
    for (dl, dr), wz in zip(enc, gyro):
        f.predict(dt)
        f.gyro(wz, sigma_g)
        quiet = quiet + 1 if dl == dr == 0 else 0
        if still and quiet > 0.5 / dt:               # no tick for 0.5 s
            used = f.standstill()
        else:
            used = f.encoder((dl + dr) / 2 / dt, (dr - dl) / c1.L / dt, twist_covariance(dl, dr, dt, k), gate)
        rejected += not used
        out.append(f.x)
        cov.append(f.P[:3, :3])
    return np.array(out), np.array(cov), rejected
# --8<-- [end:fuse]


# --8<-- [start:ukf]
def sigma_points(x, P, alpha=1.0, beta=0.0, kappa=None):
    """2n+1 points with weights for the mean and for the covariance. Use beta = 2 only with alpha << 1."""
    n = len(x)
    kappa = 3.0 - n if kappa is None else kappa      # n + kappa = 3 matches a Gaussian's 4th moment
    lam = alpha ** 2 * (n + kappa) - n
    A = np.linalg.cholesky((n + lam) * P)            # columns are the offsets
    pts = np.vstack([x, x + A.T, x - A.T])
    wm = np.full(2 * n + 1, 0.5 / (n + lam))
    wm[0] = lam / (n + lam)
    wc = wm.copy()
    wc[0] += 1 - alpha ** 2 + beta
    return pts, wm, wc


def unscented(f, x, P, **kw):
    """Push N(x, P) through f. Returns mean, covariance and cross-covariance Cov(x, f(x))."""
    pts, wm, wc = sigma_points(x, P, **kw)
    y = np.array([f(p) for p in pts])
    m = wm @ y
    dy, dx = y - m, pts - x
    return m, (wc * dy.T) @ dy, (wc * dx.T) @ dy


def ukf_update(x, P, z, h, R, **kw):
    zhat, S, C = unscented(h, x, P, **kw)
    S = S + R
    K = np.linalg.solve(S, C.T).T                    # K = Cov(x, z) S^-1: no Jacobian
    return x + K @ (z - zhat), P - K @ S @ K.T
# --8<-- [end:ukf]


# --8<-- [start:eskf]
class AttitudeEskf:
    """Nominal state: R (body -> world) and gyro bias b. Error state: (dtheta, db) in the body frame."""

    def __init__(self, R0=np.eye(3), sigma_th=0.1, sigma_b=0.02):
        self.R, self.b = R0.copy(), np.zeros(3)
        self.P = np.diag([sigma_th ** 2] * 3 + [sigma_b ** 2] * 3)

    def predict(self, gyro, dt, sigma_g, sigma_bg):
        """sigma_g [rad/s] is the noise of one gyro sample, sigma_bg [rad/s/sqrt(s)] the bias random walk."""
        w = gyro - self.b
        dR = exp_so3(w * dt)
        self.R = self.R @ dR
        F = np.eye(6)
        F[:3, :3], F[:3, 3:] = dR.T, -dt * np.eye(3)
        Q = np.diag([(sigma_g * dt) ** 2] * 3 + [sigma_bg ** 2 * dt] * 3)
        self.P = F @ self.P @ F.T + Q

    def _correct(self, r, H, R, gate=math.inf):
        S = H @ self.P @ H.T + R
        if r @ np.linalg.solve(S, r) > gate:
            return False
        dx, self.P, _, _ = kf_update(np.zeros(6), self.P, r, H, R)
        self.R = self.R @ exp_so3(dx[:3])            # inject on the manifold, not by adding numbers
        self.b = self.b + dx[3:]
        J = np.eye(6)
        J[:3, :3] -= hat(0.5 * dx[:3])               # reset: the error is now measured from the new R
        self.P = J @ self.P @ J.T
        return True

    def gravity(self, acc, sigma_a, gate=math.inf):
        """Accelerometer, valid when the body does not accelerate: acc = R^T (0, 0, g)."""
        g_body = self.R.T @ np.array([0, 0, G])
        H = np.hstack([hat(g_body), np.zeros((3, 3))])
        return self._correct(acc - g_body, H, sigma_a ** 2 * np.eye(3), gate)

    def standstill(self, gyro, sigma_g):
        """Wheels stopped: the gyro reads its own bias."""
        H = np.hstack([np.zeros((3, 3)), np.eye(3)])
        return self._correct(gyro - self.b, H, sigma_g ** 2 * np.eye(3))
# --8<-- [end:eskf]


# --8<-- [start:imu]
def tilt_from_acc(a):
    """Roll and pitch of a body at rest from the specific force a = R^T (0, 0, g)."""
    return math.atan2(a[1], a[2]), math.atan2(-a[0], math.hypot(a[1], a[2]))


def complementary_step(angles, gyro, acc, dt, tau=1.0):
    """Roll and pitch for small tilt: high-pass the gyro, low-pass the accelerometer."""
    alpha = tau / (tau + dt)
    return alpha * (np.asarray(angles) + np.asarray(gyro[:2]) * dt) + (1 - alpha) * np.array(tilt_from_acc(acc))


def up_in_body(q):
    """R(q)^T z: the world z axis seen from the body, third row of the rotation matrix."""
    x, y, z, w = q
    return np.array([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)])


def mahony_step(q, integral, gyro, acc, dt, kp=1.0, ki=0.1):
    """PI feedback on the angle between measured and predicted gravity. Bias estimate = -integral."""
    e = np.cross(acc / np.linalg.norm(acc), up_in_body(q))
    integral = integral + ki * e * dt
    return quat_integrate(q, gyro + kp * e + integral, dt), integral


def madgwick_step(q, gyro, acc, dt, beta=0.05):
    """One normalized gradient-descent step on |R(q)^T z - a|^2 mixed into the gyro integration."""
    x, y, z, w = q
    f = up_in_body(q) - acc / np.linalg.norm(acc)
    J = 2 * np.array([[z, -w, x, -y], [w, z, y, x], [-2 * x, -2 * y, 0, 0]])     # df / d(x, y, z, w)
    grad = J.T @ f
    n = np.linalg.norm(grad)
    qdot = 0.5 * quat_mul(q, np.append(gyro, 0.0)) - (beta * grad / n if n > 1e-12 else 0.0)
    q = q + qdot * dt
    return q / np.linalg.norm(q)
# --8<-- [end:imu]


# --8<-- [start:rk]
def unicycle(state, v, w):
    """d/dt (x, y, theta) for a robot with body twist (v, w)."""
    return np.array([v * math.cos(state[2]), v * math.sin(state[2]), w])


def euler(state, t, dt, v, w):
    return state + dt * unicycle(state, v(t), w(t))


def rk2(state, t, dt, v, w):
    k1 = unicycle(state, v(t), w(t))
    return state + dt * unicycle(state + dt / 2 * k1, v(t + dt / 2), w(t + dt / 2))


def rk4(state, t, dt, v, w):
    k1 = unicycle(state, v(t), w(t))
    k2 = unicycle(state + dt / 2 * k1, v(t + dt / 2), w(t + dt / 2))
    k3 = unicycle(state + dt / 2 * k2, v(t + dt / 2), w(t + dt / 2))
    k4 = unicycle(state + dt * k3, v(t + dt), w(t + dt))
    return state + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


def integrate(step, v, w, duration, n):
    s, dt = np.zeros(3), duration / n
    for i in range(n):
        s = step(s, i * dt, dt, v, w)
    return s
# --8<-- [end:rk]


# --8<-- [start:icp]
def move(pose, p):
    """Apply (x, y, theta) to points (n, 2)."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return p @ np.array([[c, s], [-s, c]]) + pose[:2]


def fit_rigid(p, q):
    """Closed-form (x, y, theta) that minimizes sum |T p_i - q_i|^2 for known pairs."""
    pm, qm = p.mean(axis=0), q.mean(axis=0)
    a, b = p - pm, q - qm
    th = math.atan2(np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]), np.sum(a * b))
    return np.append(qm - move((0, 0, th), pm[None])[0], th)


def nearest(p, q):
    """Index of the closest point of q for every p, and the distance. O(N M); use a k-d tree for big clouds."""
    d2 = ((p[:, None] - q[None]) ** 2).sum(axis=2)
    i = d2.argmin(axis=1)
    return i, np.sqrt(d2[np.arange(len(p)), i])


def local_covariance(q, k=6, eps=1e-3):
    """Shape of the k-neighbourhood: unit variance along the wall, eps across it. Also returns the normals."""
    d2 = ((q[:, None] - q[None]) ** 2).sum(axis=2)
    nb = q[np.argsort(d2, axis=1)[:, :k]]
    c = nb - nb.mean(axis=1, keepdims=True)
    _, u = np.linalg.eigh(np.einsum("nki,nkj->nij", c, c))                       # ascending eigenvalues
    n, t = u[:, :, 0], u[:, :, 1]
    return np.einsum("ni,nj->nij", t, t) + eps * np.einsum("ni,nj->nij", n, n), n


def gauss_newton_step(pose, p, target, M):
    """One step for sum d_i^T M_i d_i, d_i = T p_i - target_i. Returns the new pose and the Hessian."""
    y = move(pose, p)
    d = y - target
    r = y - pose[:2]                                 # d(y)/d(theta) = r turned by 90 deg
    J = np.zeros((len(p), 2, 3))
    J[:, 0, 0] = J[:, 1, 1] = 1.0
    J[:, 0, 2], J[:, 1, 2] = -r[:, 1], r[:, 0]
    H = np.einsum("nia,nij,njb->ab", J, M, J)
    g = np.einsum("nia,nij,nj->a", J, M, d)
    return pose - np.linalg.solve(H + 1e-9 * np.eye(3), g), H


def register(p, q, pose, method="plane", max_dist=1.0, iters=60, tol=1e-5):
    """Align p to q starting at `pose`. method: point, plane or gicp. Returns pose, iterations, Hessian."""
    pose = np.asarray(pose, float)
    (Cq, n), (Cp, _) = local_covariance(q), local_covariance(p)
    H = np.zeros((3, 3))
    for it in range(1, iters + 1):
        i, dist = nearest(move(pose, p), q)
        ok = dist < max_dist                         # drop pairs that are too far apart
        if ok.sum() < 6:
            return pose, it, H
        if method == "point":
            new = fit_rigid(p[ok], q[i[ok]])
        elif method == "plane":
            new, H = gauss_newton_step(pose, p[ok], q[i[ok]], np.einsum("ni,nj->nij", n[i[ok]], n[i[ok]]))
        else:                                        # gicp: M = (C_q + R C_p R^T)^-1
            c, s = math.cos(pose[2]), math.sin(pose[2])
            R = np.array([[c, -s], [s, c]])
            new, H = gauss_newton_step(pose, p[ok], q[i[ok]], np.linalg.inv(Cq[i[ok]] + R @ Cp[ok] @ R.T))
        step, pose = new - pose, new
        if np.abs(step).max() < tol:
            break
    return pose, it, H
# --8<-- [end:icp]


# --8<-- [start:ndt]
class Ndt:
    """Normal Distributions Transform: one Gaussian per cell instead of the raw points."""

    def __init__(self, q, cell=0.5, min_points=4):
        self.cell, self.mean, self.info = cell, {}, {}
        for shift in (0.0, 0.5):                     # overlapping grids soften the jump at cell borders
            keys = np.floor(q / cell + shift).astype(int)
            for key in {tuple(k) for k in keys}:
                c = q[(keys == key).all(axis=1)]
                if len(c) < min_points:
                    continue
                S = np.cov(c.T)
                lam, U = np.linalg.eigh(S)
                lam = np.maximum(lam, 0.01 * lam[1]) + 1e-6                      # a flat wall has a singular S
                self.mean[(shift, *key)] = c.mean(axis=0)
                self.info[(shift, *key)] = U @ np.diag(1 / lam) @ U.T

    def match(self, p, pose, iters=60, tol=1e-5):
        """Maximize sum exp(-d^T S^-1 d / 2) with weighted Gauss-Newton. No nearest-neighbour search."""
        pose = np.asarray(pose, float)
        for it in range(1, iters + 1):
            y = move(pose, p)
            rows = [(k, key) for s in (0.0, 0.5) for k, key in enumerate(
                (s, *c) for c in np.floor(y / self.cell + s).astype(int)) if key in self.mean]
            if len(rows) < 6:
                break
            idx = np.array([k for k, _ in rows])
            mean = np.array([self.mean[key] for _, key in rows])
            info = np.array([self.info[key] for _, key in rows])
            d = y[idx] - mean
            w = np.exp(-0.5 * np.einsum("ni,nij,nj->n", d, info, d))
            new, _ = gauss_newton_step(pose, p[idx], mean, w[:, None, None] * info + 1e-9 * np.eye(2))
            step, pose = new - pose, new
            if np.abs(step).max() < tol:
                break
        return pose, it


def register_ndt(p, q, pose, cells=(2.0, 1.0, 0.5)):
    """Coarse to fine: big cells pull from far away, small cells give the accuracy."""
    total = 0
    for cell in cells:
        pose, n = Ndt(q, cell).match(p, pose)
        total += n
    return pose, total
# --8<-- [end:ndt]


# ---------------------------------------------------------------- experiments behind the chapter's numbers
def rms(e):
    return float(np.sqrt(np.mean(np.square(e))))


def deg(x):
    return np.degrees(x)


def show_gauss():
    print("13.2 covariance propagation")
    f = lambda p: np.array([p[0] * math.cos(p[1]), p[0] * math.sin(p[1])])          # noqa: E731
    rng = np.random.default_rng(1)
    for r, sr, sa in ((3.0, 0.015, math.radians(0.5)), (3.0, 0.015, math.radians(20))):
        P = np.diag([sr ** 2, sa ** 2])
        m, C = propagate_linear(f, (r, math.pi / 2), P)
        s = rng.normal((r, math.pi / 2), (sr, sa), (200000, 2))
        y = np.stack([s[:, 0] * np.cos(s[:, 1]), s[:, 0] * np.sin(s[:, 1])], axis=1)
        print(f"  range {r} m, sigma_a {deg(sa):4.1f} deg: linear mean y={m[1]:.4f} sx={math.sqrt(C[0, 0]):.4f} "
              f"sy={math.sqrt(C[1, 1]):.4f} | MC mean y={y[:, 1].mean():.4f} sx={y[:, 0].std():.4f} sy={y[:, 1].std():.4f}")


def covariance_run(joseph, kind, steps=500, dt=0.02):
    """Distance sensor 1 cm, biased speed sensor 3 mm/s, start almost unknown. Returns first bad step and P."""
    F = np.array([[1, dt, 0], [0, 1, 0], [0, 0, 1]], kind)
    H = np.array([[1, 0, 0], [0, 1, 1]], kind)
    Q, R = np.diag([0, 1e-8, 1e-8]).astype(kind), np.diag([1e-4, 1e-5]).astype(kind)
    x, P, first = np.zeros(3, kind), np.diag([100, 100, 1]).astype(kind), None
    for i in range(steps):
        x, P = kf_predict(x, P, F, Q)
        x, P, _, _ = kf_update(x, P, np.zeros(2, kind), H, R, joseph)
        if first is None and np.linalg.eigvalsh(0.5 * (P + P.T).astype(float))[0] < 0:
            first = i
    return first, 0.5 * (P + P.T)


def show_kf():
    print("13.3 linear KF")
    x, P = np.array([2.0]), np.array([[0.04]])
    x, P = kf_predict(x, P, np.eye(1), np.array([[0.01]]), 0.5)
    print(f"  predict x={x[0]:.4f} P={P[0, 0]:.4f}")
    x, P, nu, nis = kf_update(x, P, np.array([2.6]), np.eye(1), np.array([[0.01]]))
    print(f"  update  nu={nu[0]:.3f} NIS={nis:.4f} x={x[0]:.4f} P={P[0, 0]:.6f} sigma={math.sqrt(P[0, 0]):.4f}")
    print("  short form against Joseph form, state (distance, speed, sensor bias), 50 Hz, 10 s")
    for name, joseph, kind in (("short, float32", False, np.float32), ("Joseph, float32", True, np.float32),
                               ("Joseph, float64", True, np.float64)):
        first, P = covariance_run(joseph, kind)
        lam = np.linalg.eigvalsh(P.astype(float))
        print(f"    {name:16s}: smallest eigenvalue at the end {lam[0]:+.3e}, first negative at step {first}")
    P, H, R = np.array([[0.05]]), np.eye(1), np.array([[0.01]])
    for K in (0.8333333, 1.2):
        A = 1 - K
        print(f"    gain {K:.3f}: short form {A * P[0, 0]:+.5f}, Joseph {A * P[0, 0] * A + K * R[0, 0] * K:.5f}")


def fusion_run(args):
    """One simulated drive: per method (position rms, end, heading rms, end), plus filter diagnostics."""
    seed, slip = args
    truth, enc, gyro = simulate(seed, slip=slip)
    runs = {"encoder": (dead_reckoning(enc), None, 0), "raw gyro": (dead_reckoning(enc, gyro), None, 0)}
    if slip:                                         # what each ingredient is worth
        runs["EKF, no scale state"] = run_ekf(enc, gyro, scale=False)
        runs["EKF, no gate"] = run_ekf(enc, gyro, gate=math.inf)
        runs["EKF, no standstill"] = run_ekf(enc, gyro, still=False)
    runs["EKF"] = run_ekf(enc, gyro)
    row = {}
    for name, (r, cov, rejected) in runs.items():
        d, th = np.hypot(*(r[:, :2] - truth[:, :2]).T), np.degrees(r[:, 2] - truth[:, 2])
        e = r[-1, :3] - truth[-1]
        extra = (np.nan,) * 4 if cov is None else (e @ np.linalg.solve(cov[-1], e), *r[-1, 5:7], rejected)
        row[name] = (rms(d), d[-1], rms(th), abs(th[-1]), *extra)
    return row


def show_ekf(seeds=8):
    print("13.4 EKF 2D against dead reckoning, 3 laps of a 1.2 m square, true L 0.229 m, firmware L 0.223 m")
    truth, enc, gyro = simulate(0, slip=False)
    dist = np.hypot(*np.diff(truth[:, :2], axis=0).T).sum()
    print(f"  {0.02 * len(enc):.0f} s, {dist:.1f} m, {seeds} runs; true bias 0.80 deg/s, true scale {0.229 / 0.223 - 1:.4f}")
    with ProcessPoolExecutor() as pool:
        rows = list(pool.map(fusion_run, [(s, slip) for slip in (False, True) for s in range(seeds)]))
    for slip, part in ((False, rows[:seeds]), (True, rows[seeds:])):
        print(f"  slip={slip}")
        for name in part[0]:
            m = np.mean([r[name] for r in part], axis=0)
            more = "" if np.isnan(m[4]) else (f" | NEES {m[4]:6.1f}, bias {deg(m[5]):.3f} deg/s, scale {m[6]:.4f}, "
                                              f"rejected {m[7]:.1f}")
            print(f"    {name:19s} position rms {m[0] * 1e3:6.1f} mm, end {m[1] * 1e3:6.1f} | "
                  f"heading rms {m[2]:5.2f} deg, end {m[3]:5.2f}{more}")
    ekf, cov, _ = run_ekf(enc, gyro)
    print("  one run without slip: what the filter claims")
    for t in (3, 9, 12, 30, 60, 105):
        i = min(round(t / 0.02), len(cov) - 1)
        print(f"    t={i * 0.02:5.1f} s: sigma_x {math.sqrt(cov[i, 0, 0]) * 1e3:5.1f} mm, sigma_theta "
              f"{deg(math.sqrt(cov[i, 2, 2])):.3f} deg, bias {deg(ekf[i, 5]):.3f} deg/s, scale {ekf[i, 6]:+.4f}")


def show_ukf():
    print("13.6 UKF")
    f = lambda p: np.array([p[0] * math.cos(p[1]), p[0] * math.sin(p[1])])          # noqa: E731
    x, P = np.array([1.0, math.pi / 2]), np.diag([0.02 ** 2, math.radians(15) ** 2])
    pts, wm, wc = sigma_points(x, P)
    print("  sigma points (r, a_deg):", [(round(float(a), 4), round(float(deg(b)), 2)) for a, b in pts], "wm", wm.round(4), "wc", wc.round(4))
    m, C = propagate_linear(f, x, P)
    print(f"  linear  : mean ({m[0]:+.4f}, {m[1]:.4f}) sx {math.sqrt(C[0, 0]):.4f} sy {math.sqrt(C[1, 1]):.4f}")
    m, C, _ = unscented(f, x, P)
    print(f"  UT      : mean ({m[0]:+.4f}, {m[1]:.4f}) sx {math.sqrt(C[0, 0]):.4f} sy {math.sqrt(C[1, 1]):.4f}")
    C = unscented(f, x, P, beta=2.0)[1]
    print(f"  UT, beta=2 with alpha=1: sy {math.sqrt(C[1, 1]):.4f}")
    s = np.random.default_rng(0).normal(x, np.sqrt(np.diag(P)), (1000000, 2))
    y = np.stack([s[:, 0] * np.cos(s[:, 1]), s[:, 0] * np.sin(s[:, 1])], axis=1)
    print(f"  MC 1e6  : mean ({y[:, 0].mean():+.4f}, {y[:, 1].mean():.4f}) sx {y[:, 0].std():.4f} sy {y[:, 1].std():.4f}")
    print(f"  exact mean y = exp(-sigma^2/2) = {math.exp(-P[1, 1] / 2):.4f}")
    _, wm, wc = sigma_points(np.zeros(15), np.eye(15), alpha=1e-3, beta=2.0, kappa=0.0)
    print(f"  robot_localization defaults, n=15: wm0 = {wm[0]:.0f}, wc0 = {wc[0]:.0f}, wi = {wm[1]:.0f}")
    y = np.array([f(p) for p in sigma_points(x, P, alpha=1e-3, beta=2.0, kappa=0.0)[0]])
    w = sigma_points(x, P, alpha=1e-3, beta=2.0, kappa=0.0)[1]
    print(f"  mean y with alpha=1e-3: float64 {w @ y[:, 1]:.6f}, float32 {np.sum(w.astype(np.float32) * y[:, 1].astype(np.float32), dtype=np.float32):.6f}")


def imu_data(seed=0, seconds=60, rate=100, bias=(0.5, -0.3, 0.4), acc_pulse=0.8, sigma_g=0.003, sigma_a=0.05):
    """AMR on ramps: roll/pitch up to 5 deg, yaw turns, bursts of 0.8 m/s^2. Bias in deg/s."""
    rng = np.random.default_rng(seed)
    t = np.arange(seconds * rate) / rate
    roll, pitch = math.radians(3) * np.sin(0.3 * t), math.radians(5) * np.sin(0.2 * t)
    yaw = 0.5 * np.sin(0.1 * t)
    a_fwd = acc_pulse * np.where((t % 10) < 0.5, 1.0, np.where(((t % 10) >= 5) & ((t % 10) < 5.5), -1.0, 0.0))
    Rt = [exp_so3([0, 0, y]) @ exp_so3([0, p, 0]) @ exp_so3([r, 0, 0]) for r, p, y in zip(roll, pitch, yaw)]
    gyro = np.array([log_so3(a.T @ b) for a, b in zip(Rt[:-1], Rt[1:])]) * rate
    acc = np.array([R.T @ np.array([0, 0, G]) + np.array([a, 0, 0]) for R, a in zip(Rt, a_fwd)])
    gyro = gyro + np.radians(bias) + rng.normal(0, sigma_g, gyro.shape)
    return np.array(Rt), gyro, acc + rng.normal(0, sigma_a, acc.shape), 1 / rate


def attitude_errors(R_est, R_true):
    """Tilt error (angle between the two estimates of `up`) and yaw error, in degrees."""
    tilt = deg(np.arccos(np.clip(np.einsum("ni,ni->n", R_est[:, 2], R_true[:, 2]), -1, 1)))
    yaw = np.arctan2(R_est[:, 1, 0], R_est[:, 0, 0]) - np.arctan2(R_true[:, 1, 0], R_true[:, 0, 0])
    return tilt, deg((yaw + np.pi) % (2 * np.pi) - np.pi)


def run_imu_filters(data):
    from se3_quaternion_slerp import matrix_from_quat, matrix_from_rpy
    Rt, gyro, acc, dt = data
    n, q0 = len(gyro), np.array([0, 0, 0, 1.0])
    est = {k: [np.eye(3)] for k in ("gyro only", "accelerometer only", "complementary 1 s", "Mahony", "Madgwick", "ESKF, gated")}
    qg, qm, integ, qw, ang = q0, q0, np.zeros(3), q0, np.zeros(2)
    f = AttitudeEskf()
    for i in range(n):
        g, a = gyro[i], acc[i + 1]
        qg = quat_integrate(qg, g, dt)
        ang = complementary_step(ang, g, a, dt)
        qm, integ = mahony_step(qm, integ, g, a, dt)
        qw = madgwick_step(qw, g, a, dt)
        f.predict(g, dt, 0.003, 1e-4)
        f.gravity(a, 0.2, gate=11.3)
        for k, R in zip(est, (matrix_from_quat(qg), matrix_from_rpy(*tilt_from_acc(a), 0), matrix_from_rpy(*ang, 0),
                              matrix_from_quat(qm), matrix_from_quat(qw), f.R)):
            est[k].append(R)
    return {k: attitude_errors(np.array(v), Rt) for k, v in est.items()}, -integ, f


def show_eskf():
    print("13.8 ESKF")
    f, w = AttitudeEskf(sigma_th=0.3), np.array([0, 0.5, 0])
    R, rng, b = np.eye(3), np.random.default_rng(3), np.array([0.02, -0.01, 0.015])
    peak = 0.0
    for i in range(3000):                            # pitch through +-90 deg: Euler angles would break
        R = R @ exp_so3(w * 0.01)
        f.predict(w + b + rng.normal(0, 0.003, 3), 0.01, 0.003, 1e-5)
        f.gravity(R.T @ np.array([0, 0, G]) + rng.normal(0, 0.05, 3), 0.05)
        if i > 1000:
            peak = max(peak, float(deg(np.arccos(np.clip(f.R[2] @ R[2], -1, 1)))))
    print(f"  pitching 860 deg in 30 s: worst tilt error after 10 s {peak:.3f} deg, bias {f.b.round(4)} (true {b})")
    print(f"  sigma of dtheta along gravity {deg(math.sqrt((f.R[2] @ f.P[:3, :3] @ f.R[2]))):.2f} deg, "
          f"across {deg(math.sqrt(f.P[1, 1])):.3f} deg")
    f = AttitudeEskf()
    for _ in range(200):
        f.predict(np.array([0, 0, 0.0140]), 0.01, 0.003, 1e-5)
        f.standstill(np.array([0, 0, 0.0140]), 0.003)
    print(f"  2 s standstill: bias z {f.b[2]:.5f} (true 0.01400), sigma {math.sqrt(f.P[5, 5]):.6f} rad/s")
    a = np.array([0.8, 0, G])
    print(f"  one step by hand: acc {a} against (0,0,g): residual {a - np.array([0, 0, G])}, "
          f"H row x = {hat([0, 0, G])[0]}")


def imu_run(seed):
    out, bias, f = run_imu_filters(imu_data(seed))
    half = {k: (rms(tilt[2000:]), tilt[2000:].max(), abs(yaw[-1])) for k, (tilt, yaw) in out.items()}
    return half, deg(bias), deg(f.b)


def show_imu(seeds=4):
    print("13.7 IMU attitude filters")
    for a in (0.8, 0.4 * 3.0):
        print(f"  accelerating at {a:.2f} m/s^2 on flat floor fakes {deg(math.atan2(a, G)):.2f} deg of tilt")
    b, n, r = math.radians(0.5), 0.003, 100
    for t in (10, 60, 600):
        print(f"  gyro only after {t:3d} s: bias 0.5 deg/s -> {deg(b * t):6.1f} deg, white noise -> {deg(n * math.sqrt(t / r)):.3f} deg")
    print(f"  complementary: steady error from bias = b * tau = {0.5 * 1.0:.2f} deg; Madgwick beta for 0.5 deg/s per axis = "
          f"{math.sqrt(3) / 2 * b:.5f}")
    print(f"  |a| while accelerating at 0.8 m/s^2: {math.hypot(G, 0.8):.3f} m/s^2, only {100 * (math.hypot(G, 0.8) / G - 1):.2f} % above g")
    with ProcessPoolExecutor() as pool:
        rows = list(pool.map(imu_run, range(seeds)))
    for k in rows[0][0]:
        m = np.mean([r[0][k] for r in rows], axis=0)
        yaw = "  no yaw" if k in ("accelerometer only", "complementary 1 s") else f"{m[2]:5.1f} deg"
        print(f"    {k:20s} tilt rms {m[0]:6.2f} deg, max {m[1]:6.2f} deg, yaw error after 60 s {yaw}")
    print(f"    bias (deg/s), true (0.5, -0.3, 0.4): Mahony {rows[0][1].round(2)}, ESKF {rows[0][2].round(2)}")


def show_rk():
    print("13.5 integration")
    w0 = lambda t: 0.5                                                              # noqa: E731
    v0 = lambda t: 0.2                                                              # noqa: E731
    T = math.pi / 2 / 0.5
    end = np.array([0.4, 0.4, math.pi / 2])
    vs = lambda t: 0.2 + 0.1 * math.sin(2 * t)                                      # noqa: E731
    ws = lambda t: 0.4 + 1.2 * math.sin(1.3 * t)                                    # noqa: E731
    S = lambda t: 0.2 * t + 0.05 * (1 - math.cos(2 * t))                            # noqa: E731
    A = lambda t: 0.4 * t + 1.2 / 1.3 * (1 - math.cos(1.3 * t))                     # noqa: E731

    def path(step, n, duration=10.0):
        s, out, dt = np.zeros(3), [], duration / n
        for i in range(n):
            if step == "arc":                        # exact arc on true increments, as an encoder gives them
                ds, dth = S((i + 1) * dt) - S(i * dt), A((i + 1) * dt) - A(i * dt)
                s = np.array([*c1.odom_step(s, ds - dth * c1.L / 2, ds + dth * c1.L / 2)[:2], s[2] + dth])
            else:
                s = step(s, i * dt, dt, vs, ws)
            out.append(s[:2])
        return np.array(out)

    fine = path(rk4, 5000)
    for hz in (50, 10, 5):
        n = round(T * hz)
        e = [np.hypot(*(integrate(s, v0, w0, T, n) - end)[:2]) * 1e3 for s in (euler, rk2, rk4)]
        ref = fine[500 // hz - 1::500 // hz]
        m = [np.hypot(*(path(s, 10 * hz) - ref).T).max() * 1e3 for s in (euler, rk2, rk4, "arc")]
        print(f"  {hz:2d} Hz constant twist, end error: Euler {e[0]:.3f} RK2 {e[1]:.5f} RK4 {e[2]:.2e} mm | "
              f"varying twist 10 s, worst error: Euler {m[0]:.3f} RK2 {m[1]:.4f} RK4 {m[2]:.2e} encoder arc {m[3]:.4f} mm")
    print("  error budget on a straight run, k = 1e-5 m, radius error 1 %, left/right radius mismatch 0.2 %")
    for d in (1, 5, 20):
        rx, ry = math.sqrt(1e-5 * d / 2), math.sqrt(2e-5 * d ** 3 / (3 * c1.L ** 2))
        th = 0.002 * d / c1.L
        sy = d * (1 - math.cos(th)) / th
        print(f"    D={d:3d} m: random along {rx * 1e3:6.1f} mm, random across {ry * 1e3:8.1f} mm | systematic along "
              f"{0.01 * d * 1e3:6.0f} mm, across {sy * 1e3:7.0f} mm")


def show_cov():
    print("13.5 covariance for robot_localization, repo A at 0.2 m/s, 0.5 rad/s, 50 Hz")
    dt, v, w = 0.02, 0.2, 0.5
    dl, dr = (v - w * c1.L / 2) * dt, (v + w * c1.L / 2) * dt
    print(f"  dl={dl * 1e3:.4f} mm dr={dr * 1e3:.4f} mm tick={TICK * 1e3:.4f} mm")
    print(f"  slip noise k|d|: {1e-5 * dl:.3e} {1e-5 * dr:.3e} m^2, quantization tick^2/6 = {TICK ** 2 / 6:.3e} m^2")
    C = twist_covariance(dl, dr, dt, 1e-5)
    print(f"  Var(v)={C[0, 0]:.3e} Var(w)={C[1, 1]:.3e} Cov={C[0, 1]:.3e}; sigma {math.sqrt(C[0, 0]):.4f} m/s, {math.sqrt(C[1, 1]):.4f} rad/s")
    print("  repo A sends Var(v)=1e-3, Var(w)=1e-2: sigma 0.0316 m/s, 0.1 rad/s")
    n = 0.05 * w
    print(f"  5 % scale error on w = {n:.3f} rad/s. Over T it gives eps*w*T; white noise of the same sigma gives sigma*sqrt(T*dt)")
    for T in (1.0, math.pi / 2 / w):
        print(f"    T={T:.2f} s: scale error {deg(n * T):.2f} deg, same sigma as white noise {deg(n * math.sqrt(T * dt)):.3f} deg, "
              f"inflate the variance by T/dt = {T / dt:.0f}")
    for Re, Rg, b in ((1e-2, 0.003 ** 2, 0.014), (C[1, 1], 0.003 ** 2, 0.014)):
        g = Re / (Re + Rg)
        print(f"  weight of the gyro when both rates are fused: {g:.4f} -> a bias of {b} rad/s leaks {b * g:.5f} rad/s = {deg(b * g * 60):.1f} deg/min")


def scan_pair(true, seed=0, noise=0.015, walls=None):
    """Two scans of the room of chapter 9: reference at the origin, second one from pose `true`."""
    rng = np.random.default_rng(seed)
    a = np.arange(c3.N_BINS) * 2 * np.pi / c3.N_BINS
    keep = c3.ROOM
    try:
        if walls is not None:
            c3.ROOM = walls
        r0 = c3.raycast(np.zeros_like(a), np.zeros_like(a), a)
        r1 = c3.raycast(np.full_like(a, true[0]), np.full_like(a, true[1]), a + true[2])
    finally:
        c3.ROOM = keep
    out = []
    for r in (r0, r1):
        ok = r < 8.0
        r = np.where(ok, r, 0.0) + rng.normal(0, noise, len(r))
        out.append(np.stack([r * np.cos(a), r * np.sin(a)], axis=1)[ok])
    return out


def match(method, p, q, guess):
    if method == "ndt":
        return register_ndt(p, q, guess)
    return register(p, q, guess, method)[:2]


def pose_error(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1]), abs(float(c1.wrap(a[2] - b[2])))


METHODS = ("point", "plane", "gicp", "ndt")
TRUE_MOVE = np.array([0.30, -0.10, math.radians(8)])


def basin_run(args, trials=16):
    """Share of starts that converge to the truth, for one method and one size of initial error."""
    method, off, ang = args
    q, p = scan_pair(TRUE_MOVE, 0)
    p, ok = p[::3], 0
    for i, d in enumerate(np.random.default_rng(5).uniform(0, 2 * np.pi, trials)):
        guess = TRUE_MOVE + [off * math.cos(d), off * math.sin(d), (-1) ** i * math.radians(ang)]
        et, ea = pose_error(match(method, p, q, guess)[0], TRUE_MOVE)
        ok += et < 0.05 and ea < math.radians(1)
    return 100 * ok / trials


def show_icp():
    print("14.1 scan matching, room of chapter 9, 360 rays, 15 mm noise")
    p = np.array([[1.0, 0.0], [0.0, 1.0]])
    q = move((0.5, 0.2, math.radians(30)), p)
    T = fit_rigid(p, q)
    print(f"  two pairs by hand: q={q.round(4).tolist()} -> t=({T[0]:.4f}, {T[1]:.4f}) theta={deg(T[2]):.2f} deg")
    for m in METHODS:
        runs = [match(m, *scan_pair(TRUE_MOVE, s)[::-1], (0, 0, 0)) for s in range(6)]
        e = np.array([pose_error(T, TRUE_MOVE) for T, _ in runs])
        print(f"  {m:5s} from zero guess: {np.mean([i for _, i in runs]):4.1f} iterations, "
              f"error {rms(e[:, 0]) * 1e3:5.1f} mm, {deg(rms(e[:, 1])):.3f} deg")
    print("  share of 16 starts that end within 5 cm and 1 deg, by size of the initial error")
    sizes = ((0.2, 10), (0.5, 10), (1.0, 10), (1.5, 10), (0.2, 30), (0.2, 60), (0.2, 75))
    with ProcessPoolExecutor() as pool:
        share = list(pool.map(basin_run, [(m, *s) for s in sizes for m in METHODS]))
    for i, (off, ang) in enumerate(sizes):
        print(f"    {off:.1f} m, {ang:2d} deg: " + ", ".join(f"{m} {s:3.0f} %" for m, s in zip(METHODS, share[4 * i:])))
    corridor = np.array([(-20.0, -1.0, 20.0, -1.0), (-20.0, 1.0, 20.0, 1.0)])
    for name, walls in (("room", None), ("corridor", corridor)):
        q, p = scan_pair((0.3, 0.0, 0.0), 0, walls=walls)
        T, it, H = register(p, q, (0, 0, 0), "plane")
        lam, U = np.linalg.eigh(H / len(p))
        sd = 0.015 * math.sqrt(2) / np.sqrt(np.maximum(lam * len(p), 1e-12))
        print(f"  {name:8s}: moved 0.300 m along x, matcher says {T[0]:.3f} m; eigenvalues of H/N {lam.round(5)}, "
              f"weakest direction {U[:, 0].round(2)} sigma {sd[0] * 1e3:.1f} mm")


def dense_mults(n, m):
    """Multiplications of one dense predict + Joseph update: n states, m measurements."""
    predict = 2 * n ** 3                                     # F P, (F P) F^T
    gain = m * n * n + m * m * n + m ** 3 // 3 + m * m * n   # H P, (H P) H^T, factorize S, solve for K
    joseph = n * n * m + 2 * n ** 3 + n * m * m + n * n * m  # K H, A P A^T, K R, (K R) K^T
    return predict + gain + joseph


def show_cost():
    print("13.9 cost: float32 state + covariance, multiplications per predict + update")
    for name, n, m in (("EKF 2D, n=7, m=3", 7, 3), ("ESKF attitude, n=6, m=3", 6, 3),
                       ("robot_localization, n=15, m=4", 15, 4), ("UKF covariance, n=15, 31 points", 15, 4)):
        mul = dense_mults(n, m) if "UKF" not in name else n ** 3 // 3 + 2 * (2 * n + 1) * (n * n + n * m + m * m)
        print(f"  {name:32s} RAM {(n + n * n) * 4:5d} B, {mul:6d} mul")


SECTIONS = dict(gauss=show_gauss, kf=show_kf, ekf=show_ekf, ukf=show_ukf, eskf=show_eskf, imu=show_imu, rk=show_rk,
                cov=show_cov, icp=show_icp, cost=show_cost)

if __name__ == "__main__":
    for name in sys.argv[1:] or SECTIONS:
        SECTIONS[name]()
