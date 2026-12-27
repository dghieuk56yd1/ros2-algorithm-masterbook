#!/usr/bin/env python3
"""Chapters 10 and 21: camera model and calibration, PnP + RANSAC, visual servoing, 6D pose filtering, micro-ROS framing.

Run from the repo root to print every number used in the chapter (about 1.5 min):
    python3 docs/scripts/perception_microros.py
    python3 docs/scripts/perception_microros.py pnp servo      # one section: camera zhang pnp p3p flat servo filter moving link clock isr
Units are SI (m, rad); image coordinates in pixels. Optical frame: x right, y down, z forward.
T_co maps object coordinates into the camera frame. Requires numpy.
"""
import math
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from handeye_axxb import inv, make, nearest_rotation, rot_exp, rot_log  # noqa: E402

K_CAM = np.array([[764.0, 0, 319.5], [0, 764.0, 239.5], [0, 0, 1]])         # repo C, docs/nhat_ky.md:195
DIST = np.array([-0.30, 0.10, 0.001, -0.0005, 0.0])             # k1 k2 p1 p2 k3, typical cheap lens (assumed)
SIZE = (640, 480)


# --8<-- [start:camera]
def distort(xy, d):
    """Ideal normalized coordinates (x/z, y/z) -> distorted ones. d = k1 k2 p1 p2 k3 (OpenCV order)."""
    x, y = xy[..., 0], xy[..., 1]
    r2 = x * x + y * y
    radial = 1 + r2 * (d[0] + r2 * (d[1] + r2 * d[4]))
    return np.stack([x * radial + 2 * d[2] * x * y + d[3] * (r2 + 2 * x * x),
                     y * radial + d[2] * (r2 + 2 * y * y) + 2 * d[3] * x * y], axis=-1)


def project(K, d, T_co, X):
    """Object points (n, 3) -> pixels (n, 2)."""
    P = X @ T_co[:3, :3].T + T_co[:3, 3]
    uv = distort(P[:, :2] / P[:, 2:], d)
    return np.stack([K[0, 0] * uv[:, 0] + K[0, 1] * uv[:, 1] + K[0, 2], K[1, 1] * uv[:, 1] + K[1, 2]], axis=-1)


def undistort(K, d, uv, iters=20):
    """Pixels -> ideal normalized coordinates. The distortion has no closed inverse: fixed-point iteration."""
    y = (uv[..., 1] - K[1, 2]) / K[1, 1]
    seen = np.stack([(uv[..., 0] - K[0, 2] - K[0, 1] * y) / K[0, 0], y], axis=-1)
    xy = seen.copy()
    for _ in range(iters):
        xy = xy + (seen - distort(xy, d))
    return xy


def fold_radius(d):
    """Radius r where the radial distortion turns back (d r_d / d r = 0). Points outside fold into the image."""
    k1, k2, k3 = d[0], d[1], d[4]
    roots = np.roots([7 * k3, 5 * k2, 3 * k1, 1.0])             # polynomial in r^2
    real = [z.real for z in roots if abs(z.imag) < 1e-9 and z.real > 0]
    return math.sqrt(min(real)) if real else math.inf
# --8<-- [end:camera]


# --8<-- [start:homography]
def homography(a, b):
    """H with b ~ H a from n >= 4 points (n, 2): normalized DLT."""
    def normalizer(p):
        c, s = p.mean(0), math.sqrt(2) / np.linalg.norm(p - p.mean(0), axis=1).mean()
        return np.array([[s, 0, -s * c[0]], [0, s, -s * c[1]], [0, 0, 1]])
    Na, Nb = normalizer(a), normalizer(b)
    a, b = a @ Na[:2, :2].T + Na[:2, 2], b @ Nb[:2, :2].T + Nb[:2, 2]
    rows = []
    for (x, y), (u, v) in zip(a, b):
        rows += [[x, y, 1, 0, 0, 0, -u * x, -u * y, -u], [0, 0, 0, x, y, 1, -v * x, -v * y, -v]]
    H = np.linalg.inv(Nb) @ np.linalg.svd(np.array(rows))[2][-1].reshape(3, 3) @ Na
    return H / H[2, 2]


def pose_from_homography(H_norm):
    """Board pose from the homography between board plane (z = 0) and normalized coordinates."""
    s = 2 / (np.linalg.norm(H_norm[:, 0]) + np.linalg.norm(H_norm[:, 1]))
    s = -s if H_norm[2, 2] < 0 else s                           # the board is in front of the camera
    r1, r2, t = (s * H_norm).T
    return make(nearest_rotation(np.column_stack([r1, r2, np.cross(r1, r2)])), t)
# --8<-- [end:homography]


# --8<-- [start:zhang]
def zhang_intrinsics(Hs):
    """Closed form of Zhang: every board view gives 2 linear equations on B = K^-T K^-1."""
    def v(H, i, j):
        a, b = H[:, i], H[:, j]
        return [a[0] * b[0], a[0] * b[1] + a[1] * b[0], a[1] * b[1], a[2] * b[0] + a[0] * b[2],
                a[2] * b[1] + a[1] * b[2], a[2] * b[2]]
    V = []
    for H in Hs:
        V += [v(H, 0, 1), np.subtract(v(H, 0, 0), v(H, 1, 1))]
    S = np.array([1.0, 1.0, 1.0, 1e3, 1e3, 1e6])                # columns of very different size
    b11, b12, b22, b13, b23, b33 = np.linalg.svd(np.array(V) * S)[2][-1] * S
    v0 = (b12 * b13 - b11 * b23) / (b11 * b22 - b12 ** 2)
    lam = b33 - (b13 ** 2 + v0 * (b12 * b13 - b11 * b23)) / b11
    fx = math.sqrt(lam / b11)
    fy = math.sqrt(lam * b11 / (b11 * b22 - b12 ** 2))
    skew_ = -b12 * fx ** 2 * fy / lam
    return np.array([[fx, skew_, skew_ * v0 / fy - b13 * fx ** 2 / lam], [0, fy, v0], [0, 0, 1]])


def calibrate(board, views, iters=15, K0=None):
    """board (n, 2) [m], views: list of (n, 2) pixels. Start from Zhang (or K0), then least squares on reprojection."""
    Hs = [homography(board, uv) for uv in views]
    K = zhang_intrinsics(Hs) if K0 is None else K0
    poses = [pose_from_homography(np.linalg.inv(K) @ H) for H in Hs]
    start = K.copy()
    X = np.column_stack([board, np.zeros(len(board))])
    p, d = np.array([K[0, 0], K[1, 1], K[0, 2], K[1, 2]]), np.zeros(5)

    def residual(p, d, poses):
        Kp = np.array([[p[0], 0, p[2]], [0, p[1], p[3]], [0, 0, 1]])
        return np.concatenate([(project(Kp, d, T, X) - uv).ravel() for T, uv in zip(poses, views)])

    def move(T, e):
        return make(rot_exp(e[:3]) @ T[:3, :3], T[:3, 3] + e[3:])

    n = len(X) * 2
    mu, r = 1e-3, residual(p, d, poses)
    for _ in range(iters):
        J = np.zeros((len(r), 8 + 6 * len(views)))              # k3 stays 0: too weak to observe with a small lens
        for k, h in enumerate((1e-3,) * 4 + (1e-6,) * 4):
            dp, dd = p.copy(), d.copy()
            if k < 4:
                dp[k] += h
            else:
                dd[k - 4] += h
            J[:, k] = (residual(dp, dd, poses) - r) / h
        Kp = np.array([[p[0], 0, p[2]], [0, p[1], p[3]], [0, 0, 1]])
        for i, (T, uv) in enumerate(zip(poses, views)):         # each pose only touches its own view
            for k in range(6):
                shifted = project(Kp, d, move(T, 1e-6 * np.eye(6)[k]), X) - uv
                J[n * i:n * (i + 1), 8 + 6 * i + k] = (shifted.ravel() - r[n * i:n * (i + 1)]) / 1e-6
        H = J.T @ J
        step = np.linalg.solve(H + mu * np.diag(np.diag(H)), -J.T @ r)
        p2, d2 = p + step[:4], d + np.r_[step[4:8], 0]
        poses2 = [move(T, step[8 + 6 * i:14 + 6 * i]) for i, T in enumerate(poses)]
        r2 = residual(p2, d2, poses2)
        if r2 @ r2 < r @ r:
            p, d, poses, r, mu = p2, d2, poses2, r2, mu / 10
        else:
            mu *= 10
    s2 = r @ r / (len(r) - J.shape[1])
    sigma = np.sqrt(s2 * np.diag(np.linalg.inv(H))[:8])
    return start, p, d, math.sqrt(r @ r / (len(r) / 2)), sigma
# --8<-- [end:zhang]


# --8<-- [start:epnp]
def rigid_fit(A, B):
    """T with B = T A in the least-squares sense (Kabsch)."""
    ca, cb = A.mean(0), B.mean(0)
    R = nearest_rotation((B - cb).T @ (A - ca))
    return make(R, cb - R @ ca)


def epnp(X, xy):
    """EPnP, n >= 6 points not in one plane. X object points, xy ideal normalized image points."""
    c0 = X.mean(0)
    _, s, Vt = np.linalg.svd(X - c0, full_matrices=False)
    ctrl = np.vstack([c0, c0 + Vt * (s / math.sqrt(len(X)))[:, None]])                  # 4 control points
    alpha = np.linalg.solve(np.vstack([ctrl.T, np.ones(4)]), np.vstack([X.T, np.ones(len(X))])).T
    M = np.zeros((2 * len(X), 12))                              # unknown: control points in the camera frame
    for j in range(4):
        M[0::2, 3 * j], M[0::2, 3 * j + 2] = alpha[:, j], -alpha[:, j] * xy[:, 0]
        M[1::2, 3 * j + 1], M[1::2, 3 * j + 2] = alpha[:, j], -alpha[:, j] * xy[:, 1]
    null = np.linalg.eigh(M.T @ M)[1].T.reshape(12, 4, 3)       # rows: smallest eigenvalue first
    pairs = [(a, b) for a in range(4) for b in range(a + 1, 4)]
    rho = np.array([((ctrl[a] - ctrl[b]) ** 2).sum() for a, b in pairs])
    diff = np.array([[v[a] - v[b] for v in null[:4]] for a, b in pairs])                 # (6, 4, 3)
    best = (math.inf, None)
    for N in (1, 2, 3):                                         # start with N null vectors, keep the best result
        terms = [(i, j) for i in range(N) for j in range(i, N)]
        L = np.array([[(1 if i == j else 2) * diff[k, i] @ diff[k, j] for i, j in terms] for k in range(6)])
        bb = np.linalg.lstsq(L, rho, rcond=None)[0]             # products beta_i beta_j, then the betas
        b1 = math.sqrt(abs(bb[0])) or 1e-9
        beta = np.array([b1] + [bb[terms.index((0, j))] / b1 for j in range(1, N)] + [0.0] * (4 - N))
        for _ in range(5):                                      # Gauss-Newton on 4 betas: 6 distances must match
            c = np.einsum("i,kix->kx", beta, diff)
            J = 2 * np.einsum("kx,kix->ki", c, diff)
            beta = beta + np.linalg.lstsq(J, rho - (c ** 2).sum(1), rcond=None)[0]
        P = alpha @ np.einsum("i,ijx->jx", beta, null[:4])
        T = rigid_fit(X, P if P[:, 2].mean() > 0 else -P)
        Q = X @ T[:3, :3].T + T[:3, 3]
        err = np.inf if (Q[:, 2] <= 0).any() else np.linalg.norm(Q[:, :2] / Q[:, 2:] - xy, axis=1).mean()
        if err < best[0]:
            best = (err, T)
    return best[1]


def refine_pose(T, X, xy, iters=10):
    """Gauss-Newton on the reprojection error in normalized coordinates."""
    for _ in range(iters):
        P = X @ T[:3, :3].T + T[:3, 3]
        r = (P[:, :2] / P[:, 2:] - xy).ravel()
        J = np.zeros((len(r), 6))
        for k, (x, y, z) in enumerate(P):
            D = np.array([[1 / z, 0, -x / z ** 2], [0, 1 / z, -y / z ** 2]])
            q = P[k] - T[:3, 3]
            J[2 * k:2 * k + 2] = D @ np.hstack([-np.array([[0, -q[2], q[1]], [q[2], 0, -q[0]], [-q[1], q[0], 0]]), np.eye(3)])
        e = np.linalg.lstsq(J, -r, rcond=None)[0]
        T = make(rot_exp(e[:3]) @ T[:3, :3], T[:3, 3] + e[3:])
    return T
# --8<-- [end:epnp]


# --8<-- [start:p3p]
def p3p(X, xy):
    """All poses (at most 4) that put 3 points exactly on their 3 rays. Grunert's quartic in v = s3 / s1."""
    j = np.column_stack([xy, np.ones(3)])
    j /= np.linalg.norm(j, axis=1)[:, None]                     # unit rays; unknown: distances s1, s2, s3
    a2, b2, c2 = (float(((X[i] - X[k]) ** 2).sum()) for i, k in ((1, 2), (0, 2), (0, 1)))
    ca, cb, cg = float(j[1] @ j[2]), float(j[0] @ j[2]), float(j[0] @ j[1])
    if min(a2, b2, c2) < 1e-16:
        return []
    q = np.poly1d([1, -2 * cb, 1])                              # b^2 = s1^2 q(v)
    N = (a2 - c2) / b2 * q + np.poly1d([-1, 0, 1])              # u = s2 / s1 = N(v) / D(v)
    D = np.poly1d([-2 * ca, 2 * cg])
    quartic = D * D + N * N - 2 * cg * N * D - c2 / b2 * q * D * D
    out = []
    for v in np.roots(quartic.coeffs):
        if abs(v.imag) > 1e-6 * (1 + abs(v)) or v.real <= 0 or abs(D(v.real)) < 1e-12:
            continue
        u, v = N(v.real) / D(v.real), v.real
        if u > 0 and q(v) > 0:
            s1 = math.sqrt(b2 / q(v))
            out.append(rigid_fit(X, j * (s1 * np.array([1, u, v]))[:, None]))
    return out
# --8<-- [end:p3p]


# --8<-- [start:pnpnoise]
def flip_probability(f, side, dist, tilt, sigma):
    """Chance that the mirrored tilt of a square marker fits better: keystone [px] against the corner noise [px]."""
    keystone = f * side ** 2 * math.sin(tilt) / (2 * dist ** 2)             # difference of the two images per corner
    return keystone, 0.5 * math.erfc(keystone / sigma / math.sqrt(2))


def pnp_sigma(f, dist, radius, n, sigma):
    """Standard deviation [m] sideways (one axis) and in depth; radius = rms distance of the points
    from their centre, measured across the line of sight."""
    return dist * sigma / (f * math.sqrt(n)), dist ** 2 * sigma / (f * radius * math.sqrt(n))
# --8<-- [end:pnpnoise]


# --8<-- [start:ransac]
def pnp_ransac(X, xy, threshold, rng, p=0.99, s=6, max_iters=2000):
    """threshold in normalized units (pixels / f); s = 3 uses P3P, s >= 6 EPnP. Returns (T, inlier mask, iterations)."""
    best, need, k = np.zeros(len(X), bool), max_iters, 0
    while k < need:
        k += 1
        pick = rng.choice(len(X), s, replace=False)
        for T in p3p(X[pick], xy[pick]) if s == 3 else [epnp(X[pick], xy[pick])]:
            if T is None:
                continue
            P = X @ T[:3, :3].T + T[:3, 3]
            with np.errstate(divide="ignore", invalid="ignore"):
                ok = (P[:, 2] > 0) & (np.linalg.norm(P[:, :2] / P[:, 2:] - xy, axis=1) < threshold)
            if ok.sum() > best.sum():
                best = ok
                w = ok.mean()                                   # enough tries to draw one clean sample
                need = min(max_iters, math.ceil(math.log(1 - p) / math.log(1 - min(w ** s, 1 - 1e-12))))
    if best.sum() < max(s, 6):
        return None, best, k
    return refine_pose(epnp(X[best], xy[best]), X[best], xy[best]), best, k
# --8<-- [end:ransac]


# --8<-- [start:servo]
def interaction(x, y, Z):
    """d(x, y)/dt = L (v, w): camera twist in the optical frame, normalized image point, depth Z [m]."""
    return np.array([[-1 / Z, 0, x / Z, x * y, -(1 + x * x), y], [0, -1 / Z, y / Z, 1 + y * y, -x * y, -x]])


def ibvs(s, s_star, Z, gain):
    """s, s_star (n, 2); Z (n,) the assumed depths. Returns the camera twist."""
    L = np.vstack([interaction(x, y, z) for (x, y), z in zip(s, Z)])
    return -gain * np.linalg.pinv(L) @ (s - s_star).ravel()


def pbvs(T_star, gain):
    """T_star = pose of the current camera in the desired camera frame. Straight line, geodesic rotation."""
    R = T_star[:3, :3]
    return -gain * np.r_[R.T @ T_star[:3, 3], rot_log(R)]


def ibvs_mean(s, s_star, Z, Z_star, gain):
    """IBVS with the mean of the interaction matrices here and at the goal: no retreat for a turn about the axis."""
    L = [np.vstack([interaction(x, y, z) for (x, y), z in zip(p, d)]) for p, d in ((s, Z), (s_star, Z_star))]
    return -gain * np.linalg.pinv((L[0] + L[1]) / 2) @ (s - s_star).ravel()


def hybrid(T_star, p, p_star, Z, Z_star, gain):
    """2 1/2 D: rotation from the pose, translation from one image point p and the depth ratio Z / Z_star."""
    x, y = p
    w = -gain * rot_log(T_star[:3, :3])
    e = np.array([x - p_star[0], y - p_star[1], math.log(Z / Z_star)])
    Lv = np.array([[-1, 0, x], [0, -1, y], [0, 0, -1]]) / Z     # det = -1 / Z^3: never singular
    Lw = np.array([[x * y, -(1 + x * x), y], [1 + y * y, -x * y, -x], [-y, x, 0]])
    return np.r_[np.linalg.solve(Lv, -gain * e - Lw @ w), w]


def servo(kind, T_wc, T_wd, points, gain=0.8, dt=0.04, steps=400, depth_scale=1.0, f_scale=1.0):
    """Free-flying camera. f_scale: the focal length used by the controller divided by the true one.

    Returns final pose, log of (largest |u or v| offset / half image, image error [px], distance to goal [m]).
    """
    f, half = K_CAM[0, 0], np.array([SIZE[0] / 2, SIZE[1] / 2])
    see = lambda T: (lambda P: (P[:, :2] / P[:, 2:], P[:, 2]))((points - T[:3, 3]) @ T[:3, :3])     # noqa: E731
    s_star, Z_star = see(T_wd)
    log = []
    for _ in range(steps):
        s, Z = see(T_wc)
        if (Z < 0.02).any() or np.linalg.norm(T_wc[:3, 3]) > 20:
            break
        log.append((np.abs(s * f / half).max(), f * np.linalg.norm(s - s_star, axis=1).max(),
                    np.linalg.norm(T_wc[:3, 3] - T_wd[:3, 3])))
        if kind == "ibvs":                                      # both images are read with the same wrong f
            twist = ibvs(s / f_scale, s_star / f_scale, Z_star * depth_scale, gain)
        elif kind == "mean":
            twist = ibvs_mean(s / f_scale, s_star / f_scale, Z * depth_scale, Z_star * depth_scale, gain)
        else:                                                   # pose from PnP with the wrong f, goal known in metres
            O = points - points.mean(0)
            T_co = refine_pose(make(T_wc[:3, :3].T, T_wc[:3, :3].T @ (points.mean(0) - T_wc[:3, 3])), O, s / f_scale)
            T_do = make(T_wd[:3, :3].T, T_wd[:3, :3].T @ (points.mean(0) - T_wd[:3, 3]))
            if kind == "pbvs":
                twist = pbvs(T_do @ inv(T_co), gain)
            else:                                               # hybrid: the centre of the object is the image point
                c, g = T_co[:3, 3], T_do[:3, 3]
                twist = hybrid(T_do @ inv(T_co), c[:2] / c[2], g[:2] / g[2], c[2], g[2], gain)
        T_wc = T_wc @ make(rot_exp(twist[3:] * dt), twist[:3] * dt)
    return T_wc, np.array(log)
# --8<-- [end:servo]


# --8<-- [start:depthpose]
def depth_pose(mask, depth, K, previous=None, shrink=2):
    """Mask + depth image -> pose of an elongated object: robust centre and principal axes."""
    m = mask.copy()
    for _ in range(shrink):                                     # drop the rim: mixed foreground / background depth
        m[1:-1, 1:-1] &= m[:-2, 1:-1] & m[2:, 1:-1] & m[1:-1, :-2] & m[1:-1, 2:]
    v, u = np.nonzero(m & (depth > 0))
    if len(u) < 30:
        return None
    z = depth[v, u]
    med = np.median(z)
    keep = np.abs(z - med) < 3 * max(1.4826 * np.median(np.abs(z - med)), 0.002)         # median, MAD
    u, v, z = u[keep], v[keep], z[keep]
    P = np.column_stack([(u - K[0, 2]) / K[0, 0] * z, (v - K[1, 2]) / K[1, 1] * z, z])
    c = P.mean(0)
    axes = np.linalg.svd(P - c, full_matrices=False)[2]
    x, n = axes[0], axes[2]
    n = -n if n[2] > 0 else n                                   # normal looks at the camera
    if (x @ previous[:3, 0] if previous is not None else x[0]) < 0:
        x = -x                                                  # the long axis has no sign: keep the last one
    return make(np.column_stack([x, np.cross(n, x), n]), c)
# --8<-- [end:depthpose]


# --8<-- [start:posefilter]
class PoseFilter:
    """Constant-pose Kalman filter on (rotation vector, position) with a chi-square gate and a reset."""

    def __init__(self, sigma_rot, sigma_pos, drift_rot=0.02, drift_pos=0.005, gate=16.8, max_reject=8):
        self.R = np.diag([sigma_rot ** 2] * 3 + [sigma_pos ** 2] * 3)
        self.q = np.array([drift_rot ** 2] * 3 + [drift_pos ** 2] * 3)       # allowed random walk per second
        self.gate, self.max_reject = gate, max_reject
        self.T, self.P, self.t, self.rejected = None, None, None, 0

    def update(self, T_meas, stamp):
        """stamp: capture time of the image, not the time the result arrived. Returns (pose, accepted)."""
        if self.T is None:
            self.T, self.P, self.t, self.rejected = T_meas.copy(), self.R.copy(), stamp, 0
            return self.T, True
        P = self.P + np.diag(self.q * max(stamp - self.t, 0.0))
        e = np.r_[rot_log(T_meas[:3, :3] @ self.T[:3, :3].T), T_meas[:3, 3] - self.T[:3, 3]]
        S = P + self.R
        if e @ np.linalg.solve(S, e) > self.gate:               # 16.8: 99 % of chi-square with 6 dof
            self.rejected += 1
            if self.rejected >= self.max_reject:                # the object really moved: start again
                self.T = None
                return self.update(T_meas, stamp)
            return self.T, False
        G = P @ np.linalg.inv(S)
        d = G @ e
        self.T = make(rot_exp(d[:3]) @ self.T[:3, :3], self.T[:3, 3] + d[3:])
        self.P, self.t, self.rejected = (np.eye(6) - G) @ P, stamp, 0
        return self.T, True
# --8<-- [end:posefilter]


# --8<-- [start:moving]
def symmetric_residual(R_meas, R_hat, axis, folds=0):
    """Rotation residual for an object that looks the same after a turn about its own `axis`.

    folds = 0: any turn (bottle, orange on a stick); folds = 2: half a turn (box); 4: quarter (square marker without id)."""
    a = np.asarray(axis, float)
    if folds == 0:                                              # shortest rotation that brings the two axes together
        p, q = R_hat @ a, R_meas @ a
        c = np.cross(p, q)
        n = np.linalg.norm(c)
        return c * (math.atan2(n, p @ q) / n) if n > 1e-12 else np.zeros(3)
    all_e = [rot_log(R_meas @ rot_exp(2 * math.pi * k / folds * a) @ R_hat.T) for k in range(folds)]
    return min(all_e, key=np.linalg.norm)


class MovingPoint:
    """Kalman filter for a moving object: position and velocity, driven by white acceleration of density q."""

    def __init__(self, sigma, q, p0, stamp):
        self.r, self.q, self.t = sigma ** 2, q, stamp
        self.x, self.P = np.vstack([p0, np.zeros(3)]), np.diag([sigma ** 2, 1.0])            # rows: position, velocity

    def update(self, p, stamp):
        dt, self.t = stamp - self.t, stamp
        F = np.array([[1, dt], [0, 1]])
        Q = self.q * np.array([[dt ** 3 / 3, dt ** 2 / 2], [dt ** 2 / 2, dt]])
        x, P = F @ self.x, F @ self.P @ F.T + Q
        G = P[:, 0] / (P[0, 0] + self.r)                        # same gain for x, y and z
        self.x, self.P = x + np.outer(G, p - x[0]), P - np.outer(G, P[0])
        return self.x[0]

    def ahead(self, delay):
        """Where the object is now, when the image is `delay` seconds old."""
        return self.x[0] + delay * self.x[1]
# --8<-- [end:moving]


# --8<-- [start:framing]
FLAG, ESC, XOR = 0x7E, 0x7D, 0x20


def crc16(data):
    """CRC-16/ARC: polynomial 0x8005 reflected (0xA001), start value 0, as in stream_framing_protocol.c."""
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xA001 if crc & 1 else 0)
    return crc


def crc_period(poly=0x8005, bits=16):
    """Smallest n with x^n = 1 modulo the generator: any two wrong bits closer than n bits are detected."""
    state, n = 1, 0
    while True:
        state = (state << 1) ^ ((poly | 1 << bits) if state >> (bits - 1) & 1 else 0)
        n += 1
        if state == 1:
            return n


def frame(payload, src=0x81, dst=0x00):
    """Serial frame of Micro XRCE-DDS: flag, then stuffed (src, dst, length, payload, CRC)."""
    body = bytes([src, dst, len(payload) & 0xFF, len(payload) >> 8]) + payload + crc16(payload).to_bytes(2, "little")
    out = bytearray([FLAG])
    for b in body:
        out += bytes([ESC, b ^ XOR]) if b in (FLAG, ESC) else bytes([b])
    return bytes(out)


class Deframer:
    """Byte-wise receiver. A flag byte always starts a new frame, so one lost byte costs one frame."""

    def __init__(self, address=0x00):
        self.address, self.buf, self.escaped, self.dropped = address, None, False, 0

    def feed(self, data):
        out = []
        for b in data:
            if b == FLAG:
                self.dropped += bool(self.buf)                  # the previous frame never finished
                self.buf, self.escaped = bytearray(), False
                continue
            if self.buf is None:
                continue
            if b == ESC:
                self.escaped = True
                continue
            self.buf.append(b ^ XOR if self.escaped else b)
            self.escaped = False
            if len(self.buf) >= 4 and len(self.buf) == 6 + self.buf[2] + 256 * self.buf[3]:
                payload, crc = bytes(self.buf[4:-2]), self.buf[-2] + 256 * self.buf[-1]
                if self.buf[1] == self.address and crc == crc16(payload):
                    out.append(payload)
                else:
                    self.dropped += 1
                self.buf = None
        return out
# --8<-- [end:framing]


# --8<-- [start:clock]
def clock_offset(samples, best=True):
    """samples (n, 4): t0 sent, t1 received by the agent, t2 answered, t3 back. Offset = client clock - agent clock."""
    t0, t1, t2, t3 = samples.T
    offset, rtt = ((t0 + t3) - (t1 + t2)) / 2, (t3 - t0) - (t2 - t1)
    k = int(np.argmin(rtt))
    return (offset[k], rtt[k], t3[k]) if best else (offset.mean(), rtt.mean(), t3[-1])


class ClockModel:
    """Offset + drift from the last syncs, weighted by how much each round trip exceeded the best one seen."""

    def __init__(self, keep=8, floor=0.2e-3):
        self.keep, self.floor, self.data = keep, floor, []

    def add(self, offset, rtt, t):
        self.data = (self.data + [(t, offset, rtt)])[-self.keep:]

    def offset(self, t):
        T, o, rtt = np.array(self.data).T
        w = 1 / (self.floor + (rtt - rtt.min()) / 2)            # error is at most half of the excess
        if len(T) < 3:
            return o[np.argmax(w)]
        A = np.column_stack([np.ones(len(T)), T - T[-1]]) * w[:, None]
        a, b = np.linalg.lstsq(A, o * w, rcond=None)[0]
        return a + b * (t - T[-1])
# --8<-- [end:clock]


# --8<-- [start:isr]
def count_edges(n, step, p_block, block, rng, latched=1):
    """Edges every `step` s hit a CPU that sometimes masks interrupts for `block` s. Returns the share lost.

    A GPIO interrupt remembers one pending edge per pin (latched = 1); a hardware counter loses none.
    """
    free_at, pending, lost, t = 0.0, 0, 0, 0.0
    for _ in range(n):
        t += step
        if t >= free_at:
            pending = 0
            if rng.random() < p_block:
                free_at = t + block
        elif pending < latched:
            pending += 1
        else:
            lost += 1
    return lost / n
# --8<-- [end:isr]


# ---------------------------------------------------------------- printed sections
def board_points(nx=9, ny=6, square=0.025):
    g = np.stack(np.meshgrid(np.arange(nx), np.arange(ny)), -1).reshape(-1, 2) * square
    return g - g.mean(0)


def board_views(rng, n, noise=0.2, tilt=0.6):
    """Board poses that keep every corner inside the image."""
    b, out = board_points(), []
    X = np.column_stack([b, np.zeros(len(b))])
    while len(out) < n:
        w = np.append(rng.uniform(-tilt, tilt, 2), rng.uniform(-0.3, 0.3))
        T = make(rot_exp(w), [rng.uniform(-0.12, 0.12), rng.uniform(-0.09, 0.09), rng.uniform(0.35, 0.6)])
        uv = project(K_CAM, DIST, T, X)
        if (uv > 5).all() and (uv < np.array(SIZE) - 5).all():
            out.append(uv + rng.normal(0, noise, uv.shape))
    return b, out


def show_camera():
    print("21.1 camera of repo C: 640 x 480, f = 764 px")
    print(f"  field of view {2 * math.degrees(math.atan(320 / 764)):.1f} x {2 * math.degrees(math.atan(240 / 764)):.1f} deg; "
          f"1 px at 0.3 m = {1e3 * 0.3 / 764:.2f} mm")
    P = np.array([[0.05, -0.03, 0.30]])
    xy = P[:, :2] / P[:, 2:]
    r2 = float((xy ** 2).sum())
    print(f"  point (0.05, -0.03, 0.30) m: x, y = {xy[0].round(5)}, r^2 = {r2:.5f}, radial factor "
          f"{1 + r2 * (DIST[0] + r2 * DIST[1]):.5f}, distorted {distort(xy, DIST)[0].round(5)}")
    a, b = project(K_CAM, 0 * DIST, np.eye(4), P)[0], project(K_CAM, DIST, np.eye(4), P)[0]
    print(f"  pixel without lens distortion {a.round(2)}, with {b.round(2)}: {np.linalg.norm(a - b):.2f} px")
    corner = undistort(K_CAM, DIST, np.array([[0.0, 0.0]]))
    ideal = corner[0] * 764 + [319.5, 239.5]
    print(f"  image corner (0, 0) belongs at {ideal.round(1)}: {np.linalg.norm(ideal):.1f} px of distortion")
    seen, x = np.array([-0.418194, -0.313482]), np.array([-0.418194, -0.313482])
    for k in range(1, 6):
        x = x + (seen - distort(x, DIST))
        print(f"    undistort iteration {k}: {x.round(5)}")


def show_zhang():
    print("21.1 Zhang calibration, 9 x 6 corners of 25 mm, 0.2 px of noise; truth f 764 764, c 319.5 239.5, k -0.30 0.10")
    for n, tilt in ((3, 0.6), (10, 0.6), (25, 0.6), (10, 0.1)):
        b, views = board_views(np.random.default_rng(1), n, tilt=tilt)
        try:
            K0, p, d, rms, s = calibrate(b, views)
        except (ValueError, np.linalg.LinAlgError) as e:
            print(f"  {n:2d} views, tilt {tilt}: closed form fails ({e})")
            continue
        print(f"  {n:2d} views, tilt up to {tilt} rad: closed form fx {K0[0, 0]:6.1f}; refined f {p[0]:.1f} {p[1]:.1f}, c {p[2]:.1f} {p[3]:.1f}, "
              f"k {d[0]:.3f} {d[1]:.3f}; sigma f {s[0]:.2f}, c {s[2]:.2f} {s[3]:.2f}; rms {rms:.3f} px")
    print("  what the images know about f, 10 views, 12 sets each, started at the true K:")
    for tilt in (0.1, 0.2, 0.3, 0.6, 0.8):
        runs = [calibrate(*board_views(np.random.default_rng(k), 10, tilt=tilt), K0=K_CAM) for k in range(12)]
        s, e = np.median([r[4][0] for r in runs]), math.sqrt(np.mean([(r[1][0] - 764) ** 2 for r in runs]))
        print(f"    tilt up to {math.degrees(tilt):2.0f} deg: sigma f {s:5.2f} px, real error {e:5.2f} px (rms), depth at 0.3 m off by {300 * s / 764:.1f} mm")


def scene_points(rng, n):
    return rng.uniform(-0.05, 0.05, (n, 3))


T_OBJ = make(rot_exp(np.array([0.4, -0.3, 0.2])), [0.02, -0.01, 0.35])


def pose_error(T, ref=T_OBJ):
    if T is None:                                               # no pose found
        return 180.0, math.inf
    return math.degrees(np.linalg.norm(rot_log(ref[:3, :3].T @ T[:3, :3]))), 1e3 * np.linalg.norm(T[:3, 3] - ref[:3, 3])


def show_pnp(trials=60):
    print("21.2 PnP on a 10 cm object at 0.35 m, median of", trials, "trials")
    f = K_CAM[0, 0]
    for n in (6, 10, 30, 100):
        out = []
        for k in range(trials):
            rng = np.random.default_rng(k)
            X = scene_points(rng, n)
            xy = undistort(K_CAM, DIST, project(K_CAM, DIST, T_OBJ, X) + rng.normal(0, 0.5, (n, 2)))
            T = epnp(X, xy)
            out.append((*pose_error(T), *pose_error(refine_pose(T, X, xy))))
        print("  %3d points, 0.5 px: EPnP %.2f deg %.2f mm; refined %.2f deg %.2f mm" % (n, *np.median(out, axis=0)))
    for share in (0.0, 0.2, 0.4, 0.6):
        out, tries = [], []
        for k in range(trials // 3):
            rng = np.random.default_rng(k)
            X = scene_points(rng, 50)
            uv = project(K_CAM, DIST, T_OBJ, X) + rng.normal(0, 0.5, (50, 2))
            bad = rng.random(50) < share
            uv[bad] = rng.uniform((0, 0), SIZE, (bad.sum(), 2))
            xy = undistort(K_CAM, DIST, uv)
            T, ok, it = pnp_ransac(X, xy, 2.5 / f, rng)
            naive = epnp(X, xy)                                 # None: every candidate had points behind the camera
            out.append((*pose_error(naive if naive is None else refine_pose(naive, X, xy)), *pose_error(T)))
            tries.append(it)
        need = math.log(0.01) / math.log(1 - (1 - share) ** 6) if share else 1
        r1, t1, r2, t2 = np.median(out, axis=0)
        print(f"  {100 * share:2.0f} % wrong matches: all points {r1:7.2f} deg {t1:7.1f} mm; RANSAC {r2:.2f} deg {t2:.2f} mm, "
              f"{np.median(tries):.0f} tries (formula {need:.0f}), no pose in {sum(o[3] == math.inf for o in out)} of {len(out)}")


def flipped(T):
    """Second candidate for a flat target: its normal mirrored about the line of sight."""
    n, v = T[:3, 2], T[:3, 3] / np.linalg.norm(T[:3, 3])
    axis = np.cross(n, v)
    s = np.linalg.norm(axis)
    if s < 1e-9:
        return T
    return make(rot_exp(axis / s * 2 * math.atan2(s, n @ v)) @ T[:3, :3], T[:3, 3])


def show_p3p():
    print("21.2 P3P: how many poses put 3 points exactly on their rays? 2000 random triplets")
    count, miss = np.zeros(5, int), 0
    for k in range(2000):
        rng = np.random.default_rng(k)
        X = scene_points(rng, 3)
        P = X @ T_OBJ[:3, :3].T + T_OBJ[:3, 3]
        sol = p3p(X, P[:, :2] / P[:, 2:])
        count[len(sol)] += 1
        miss += not sol or min(pose_error(T)[1] for T in sol) > 0.1
    print("  number of poses 0..4:", count.tolist(), "; the true one is missing in", miss)
    print("21.2 RANSAC with P3P against EPnP samples, 50 points, 0.5 px")
    f = K_CAM[0, 0]
    for share in (0.2, 0.4, 0.6, 0.8):
        row = []
        for s in (3, 6) if share < 0.5 else (3,):               # 6 clean points by luck: hopeless from here on
            tries, out, clock = [], [], time.perf_counter()
            for k in range(20):
                rng = np.random.default_rng(k)
                X = scene_points(rng, 50)
                uv = project(K_CAM, DIST, T_OBJ, X) + rng.normal(0, 0.5, (50, 2))
                bad = rng.permutation(50) < round(share * 50)
                uv[bad] = rng.uniform((0, 0), SIZE, (bad.sum(), 2))
                T, ok, it = pnp_ransac(X, undistort(K_CAM, DIST, uv), 2.5 / f, rng, s=s)
                tries.append(it)
                out.append(pose_error(T)[1])
            need = math.log(0.01) / math.log(1 - (1 - share) ** s)
            row.append(f"s = {s}: {np.median(tries):4.0f} tries (formula {need:6.0f}), {50 * (time.perf_counter() - clock):6.1f} ms, "
                       f"{np.median(out):.2f} mm, failed {sum(e > 5 for e in out):2d} of 20")
        if share > 0.5:
            row.append(f"s = 6 would need {math.log(0.01) / math.log(1 - (1 - share) ** 6):.0f} tries")
        print(f"  {100 * share:2.0f} % wrong: " + " | ".join(row))
    print("21.2 where the error goes: 30 points in a 10 cm cube, 0.5 px, 400 trials")
    e, r = [], []
    for k in range(400):
        rng = np.random.default_rng(k)
        X = scene_points(rng, 30)
        P = X @ T_OBJ[:3, :3].T + T_OBJ[:3, 3]
        T = refine_pose(T_OBJ, X, P[:, :2] / P[:, 2:] + rng.normal(0, 0.5 / f, (30, 2)), iters=4)
        e.append(T[:3, 3] - T_OBJ[:3, 3])
        r.append(math.sqrt(((P - P.mean(0))[:, :2] ** 2).sum(1).mean()))
    side, depth = pnp_sigma(f, T_OBJ[2, 3], np.mean(r), 30, 0.5)
    print("  std x %.3f, y %.3f, z %.3f mm" % tuple(1e3 * np.std(e, axis=0)) + f"; formula sideways {1e3 * side:.3f}, depth {1e3 * depth:.3f} mm")


def show_flat(trials=200):
    print("21.2 flat marker, 4 corners, 0.3 px noise: how often does the wrong tilt fit better?")
    for size, dist, tilt in ((0.04, 0.5, 10), (0.04, 0.5, 20), (0.04, 0.5, 40), (0.04, 0.8, 20), (0.08, 0.3, 10), (0.08, 0.3, 40)):
        X = SQUARE * (size / 0.08)
        T = make(rot_exp(np.array([math.pi, 0, 0])) @ rot_exp(np.array([0, math.radians(tilt), 0])), [0.0, 0.0, dist])
        wrong, gap = 0, []
        for k in range(trials):
            rng = np.random.default_rng(k)
            xy = (project(K_CAM, 0 * DIST, T, X) + rng.normal(0, 0.3, (4, 2)) - K_CAM[:2, 2]) / K_CAM[0, 0]
            cost = []
            for start in (T, flipped(T)):
                E = refine_pose(start, X, xy)
                P = X @ E[:3, :3].T + E[:3, 3]
                cost.append((np.linalg.norm(P[:, :2] / P[:, 2:] - xy), pose_error(E, T)[0]))
            cost.sort()
            wrong += cost[0][1] > max(tilt, 5)
            gap.append(cost[1][0] / cost[0][0])
        k0, p0 = flip_probability(K_CAM[0, 0], size, dist, math.radians(tilt), 0.3)
        print(f"  {1e3 * size:.0f} mm at {dist} m, tilted {tilt:2d} deg: wrong answer in {100 * wrong / trials:4.1f} % of the images, "
              f"second best / best error {np.median(gap):.1f}; keystone {k0:.2f} px, predicted {100 * p0:.1f} %")


SQUARE = np.array([[-0.04, -0.04, 0], [0.04, -0.04, 0], [0.04, 0.04, 0], [-0.04, 0.04, 0]])
GOAL = make(np.eye(3), [0.0, 0.0, -0.30])                       # camera 0.30 m in front of the square


def show_servo():
    print("21.4 four corners of an 80 mm square, goal 0.30 m in front of it")
    starts = {"30 deg tilt, 10 cm off": make(rot_exp(np.array([0.0, 0.5, 0.2])), [-0.20, 0.05, -0.42]),
              "120 deg about the axis": make(rot_exp(np.array([0, 0, math.radians(120)])), [0, 0, -0.30]),
              "180 deg about the axis": make(rot_exp(np.array([0, 0, math.pi - 1e-6])), [0, 0, -0.30]),
              "far corner, 98 deg turn": make(rot_exp(np.radians([13.0, 50.3, 97.8])), [-0.243, -0.248, -0.363])}
    for name, T in starts.items():
        for kind in ("ibvs", "mean", "pbvs", "hybrid"):
            if kind == "mean" and "180" in name:
                continue                                        # commands an infinite turn rate, see the text
            Tf, log = servo(kind, T, GOAL, SQUARE)
            print(f"  {name:24s} {kind}: largest |image coordinate| {log[:, 0].max():6.2f} of half the image, start {log[0, 0]:.2f}; "
                  f"farthest {log[:, 2].max():6.2f} m; end {log[-1, 1]:7.2f} px, {1e3 * log[-1, 2]:8.1f} mm")
    T = starts["30 deg tilt, 10 cm off"]
    print("  wrong model, first start:")
    for label, kw in (("depth 2 x too large", dict(depth_scale=2.0)), ("depth 2 x too small", dict(depth_scale=0.5)),
                      ("focal length + 5 %", dict(f_scale=1.05))):
        for kind in ("ibvs", "pbvs"):
            if kind == "pbvs" and "depth" in label:
                continue
            _, log = servo(kind, T, GOAL, SQUARE, **kw)
            t = np.flatnonzero(log[:, 1] > 2)
            print(f"    {label:20s} {kind}: end {log[-1, 1]:6.2f} px, {1e3 * log[-1, 2]:5.1f} mm, below 2 px after "
                  + (f"{(t[-1] + 1) * 0.04:.1f} s" if len(t) and t[-1] + 1 < len(log) else "never"))
    L = np.vstack([interaction(x, y, 0.3) for x, y in SQUARE[:, :2] / 0.3])
    L3 = L[:6]
    print(f"  interaction matrix at the goal: rank {np.linalg.matrix_rank(L)}, condition number {np.linalg.cond(L):.0f}; "
          f"3 corners only {np.linalg.cond(L3):.0f}")
    ring = 0.05 * np.array([[math.cos(a), math.sin(a), 0] for a in (0.3, 2.0, 4.0)])
    for f in (0.6, 0.99, 1.0):                                  # camera 0.3 m above the circle through the 3 points
        P = ring - np.array([f * 0.05 * math.cos(5.2), f * 0.05 * math.sin(5.2), -0.3])
        L3 = np.vstack([interaction(p[0] / p[2], p[1] / p[2], p[2]) for p in P])
        print(f"  3 points, camera above {f:.2f} of the radius of their circle: condition number {np.linalg.cond(L3):.1e}")
    x, y = 0.1, -0.05
    print(f"  worked example L(0.1, -0.05, 0.30) =\n{interaction(x, y, 0.30).round(4)}")


def synthetic_box(rng, T_co, size=(0.10, 0.04), noise=0.003):
    """Depth image and mask of a flat box in front of a wall at 0.60 m, with mixed pixels at the rim."""
    v, u = np.mgrid[0:240, 0:320]
    K = K_CAM / 2
    K[2, 2] = 1
    rays = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones(u.shape)], -1)
    n, c = T_co[:3, 2], T_co[:3, 3]
    z = (n @ c) / (rays @ n)
    local = (rays * z[..., None] - c) @ T_co[:3, :3]
    mask = (np.abs(local[..., 0]) < size[0] / 2) & (np.abs(local[..., 1]) < size[1] / 2) & (z > 0)
    depth = np.where(mask, z, 0.60) + rng.normal(0, noise, z.shape)
    grown = mask.copy()                                         # segmentation is one pixel too generous
    grown[1:-1, 1:-1] |= mask[:-2, 1:-1] | mask[2:, 1:-1] | mask[1:-1, :-2] | mask[1:-1, 2:]
    rim = grown & ~(mask[:, :] & np.roll(mask, 1, 0) & np.roll(mask, -1, 0) & np.roll(mask, 1, 1) & np.roll(mask, -1, 1))
    mix = rng.random(z.shape)
    depth = np.where(rim, depth * mix + 0.60 * (1 - mix), depth)
    return grown, np.where(rng.random(z.shape) < 0.05, 0.0, depth), K        # 5 % of the pixels have no depth


def pose_stream(rng, n=300, flip=0.05, wild=0.03, sigma=(math.radians(2.0), 0.004), move_at=None):
    """Raw poses of a still object at 30 Hz: noise, 180 deg flips of the long axis, wild detections."""
    truth, out = T_OBJ.copy(), []
    for k in range(n):
        if move_at and k == move_at:
            truth = make(truth[:3, :3], truth[:3, 3] + [0.05, 0, 0])
        T = make(rot_exp(rng.normal(0, sigma[0], 3)) @ truth[:3, :3], truth[:3, 3] + rng.normal(0, sigma[1], 3))
        u = rng.random()
        if u < flip:
            T = make(T[:3, :3] @ rot_exp(np.array([0, 0, math.pi])), T[:3, 3])
        elif u < flip + wild:
            T = make(rot_exp(rng.normal(0, 1, 3)), T[:3, 3] + rng.normal(0, 0.1, 3))
        out.append((k / 30, T, truth))
    return out


def show_filter():
    print("21.5 depth + mask -> pose, box 100 x 40 mm at 0.35 m, 3 mm depth noise")
    T = make(rot_exp(np.array([2.7, 0.2, 0.3])), [0.02, -0.01, 0.35])
    if T[2, 2] > 0:
        T = make(T[:3, :3] @ rot_exp(np.array([math.pi, 0, 0])), T[:3, 3])
    for label, shrink in (("rim kept", 0), ("rim removed", 2)):
        errs, plain = [], []
        for k in range(20):
            mask, depth, K = synthetic_box(np.random.default_rng(k), T)
            est = depth_pose(mask, depth, K, previous=T, shrink=shrink)
            errs.append((math.degrees(math.acos(min(1, est[:3, 2] @ T[:3, 2]))), 1e3 * np.linalg.norm(est[:3, 3] - T[:3, 3])))
            plain.append(1e3 * abs(depth[mask & (depth > 0)].mean() - T[2, 3]))
        print("  %-12s: normal off by %.2f deg, centre by %.2f mm" % (label, *np.median(errs, axis=0)) +
              (f"; plain mean depth over the mask is off by {np.median(plain):.1f} mm" if shrink == 0 else ""))
    print("21.5 pose stream at 30 Hz, noise 2 deg and 4 mm, 5 % flips, 3 % wild poses, 10 s")
    raw, filt, mean = [], [], []
    for k in range(20):
        rng, pf, avg = np.random.default_rng(k), PoseFilter(math.radians(2.0), 0.004), None
        for t, T, truth in pose_stream(rng):
            est, _ = pf.update(T, t)
            avg = T[:3, 3] if avg is None else avg + 0.1 * (T[:3, 3] - avg)
            if t > 1:
                raw.append(pose_error(T, truth))
                filt.append(pose_error(est, truth))
                mean.append(1e3 * np.linalg.norm(avg - truth[:3, 3]))
    for name, e in (("raw", np.array(raw)), ("gated filter", np.array(filt))):
        print("  %-13s: median %.2f deg %.2f mm, worst %6.1f deg %6.1f mm" % (name, *np.median(e, axis=0), *e.max(axis=0)))
    print(f"  low-pass alone : position median {np.median(mean):.2f} mm, worst {np.max(mean):.1f} mm")
    delay = []
    for k in range(20):
        pf = PoseFilter(math.radians(2.0), 0.004)
        for t, T, truth in pose_stream(np.random.default_rng(100 + k), move_at=150):
            est, _ = pf.update(T, t)
            if t >= 5 and np.linalg.norm(est[:3, 3] - truth[:3, 3]) < 0.01:
                delay.append(t - 5)
                break
    print(f"  object pushed by 50 mm: filter within 10 mm after {np.median(delay):.2f} s (median), {np.max(delay):.2f} s (worst)")


def show_moving():
    print("21.5 object on a conveyor, 30 Hz, 4 mm noise per axis, position error along the belt after 2 s")
    dt, sigma = 1 / 30, 0.004
    rho = 0.005 ** 2 * dt / sigma ** 2
    G = (-rho + math.sqrt(rho ** 2 + 4 * rho)) / 2
    for v in (0.02, 0.1, 0.3):
        still, moving, now_still, now_moving, rejected, delay = [], [], [], [], 0, 0.06
        for k in range(20):
            rng = np.random.default_rng(k)
            pf, mp = PoseFilter(math.radians(2.0), sigma), None
            for i in range(300):
                truth = np.array([v * i * dt, 0, 0.35])
                z = truth + rng.normal(0, sigma, 3)
                est, ok = pf.update(make(rot_exp(rng.normal(0, math.radians(2.0), 3)), z), i * dt)
                mp = mp or MovingPoint(sigma, 0.02 ** 2, z, i * dt)
                x = mp.update(z, i * dt) if i else z
                if i > 60:
                    rejected += not ok
                    still.append(est[0, 3] - truth[0])
                    moving.append(x[0] - truth[0])
                    now_still.append(still[-1] - v * delay)
                    now_moving.append(mp.ahead(delay)[0] - truth[0] - v * delay)
        rms = [1e3 * math.sqrt(np.mean(np.square(a))) for a in (still, moving, now_still, now_moving)]
        print(f"  {v:.2f} m/s: constant pose lags {-1e3 * np.mean(still):5.1f} mm (formula {1e3 * v * dt * (1 - G) / G:5.1f}), "
              f"{100 * rejected / len(still):4.1f} % gated; rms {rms[0]:5.1f} mm, with velocity {rms[1]:4.1f} mm; "
              f"at the present time, image 60 ms old: {rms[2]:5.1f} and {rms[3]:4.1f} mm")
    print("21.5 symmetric objects: residual of the same pose reported in another way")
    R = rot_exp(np.array([0.3, -0.2, 0.5]))
    for name, folds, turn in (("box, long axis flipped", 2, math.pi), ("square marker, quarter turn", 4, math.pi / 2),
                              ("bottle, turned by 73 deg", 0, math.radians(73))):
        seen = R @ rot_exp(np.array([0, 0, turn])) @ rot_exp(np.radians([1.0, 0, 0]))
        plain, sym = rot_log(seen @ R.T), symmetric_residual(seen, R, [0, 0, 1], folds)
        print(f"  {name:28s}: plain {math.degrees(np.linalg.norm(plain)):6.1f} deg, with the symmetry {math.degrees(np.linalg.norm(sym)):4.2f} deg")


CDR = {"Odometry": 724, "JointState": 124, "TFMessage": 108, "Twist": 52, "LaserScan 360": 2944}      # rclpy, bytes
MTU, HISTORY = 512, 4


def packets(cdr, mtu=MTU):
    """XRCE packets for one publish and the bytes they put on a serial line (without byte stuffing).

    The 4-byte CDR encapsulation is not sent; WRITE_DATA adds 4 bytes of ids and a 4-byte sub-header; every packet
    has a 4-byte header, a fragment one more 4-byte sub-header, a serial frame 7 bytes (flag, 2 addresses, length, CRC)."""
    data = cdr - 4 + 8
    if data + 4 <= mtu:
        return 1, data + 4 + 7
    n = math.ceil(data / (mtu - 8))
    return n, data + n * (8 + 7)


def show_link():
    print("10.1 serial frame of Micro XRCE-DDS")
    f = frame(bytes([0x80, 0x00, 0x7E, 0x7D]))
    print(f"  payload 80 00 7E 7D -> {f.hex(' ')}; CRC of '123456789' = 0x{crc16(b'123456789'):04X}")
    print(f"  period of the CRC generator: {crc_period()} bits; the largest payload has {8 * 512} bits")
    rng = np.random.default_rng(0)
    sizes = [len(frame(rng.integers(0, 256, 512, dtype=np.uint8).tobytes())) for _ in range(300)]
    print(f"  512 random bytes become {np.mean(sizes):.1f} on the wire on average, at most {1 + 2 * 518}")
    print("  message        CDR bytes  XRCE packets  fits a best-effort stream  ms at 115200  ms at 921600")
    for name, size in CDR.items():
        n, wire = packets(size)
        wire *= 1.008                                           # byte stuffing: 2 of 256 values are doubled
        print(f"  {name:14s} {size:8d}  {n:12d}  {'yes' if n == 1 else 'no ':>25s}  {10e3 * wire / 115200:12.1f}  {10e3 * wire / 921600:12.1f}")
    load = 30 * sum(1.008 * packets(CDR[k])[1] for k in ("Odometry", "JointState", "TFMessage"))
    print(f"  repo A at 30 Hz: {load / 1e3:.1f} kB/s = {100 * load * 10 / 115200:.0f} % of 115200 baud, {100 * load * 10 / 921600:.0f} % of 921600")
    print(f"  stream buffers: {MTU} B x {HISTORY} = {MTU * HISTORY} B in and the same out: a subscription cannot receive more, "
          f"a reliable publisher can (it waits for acknowledgements and refills)")
    for ppm in (20, 50):
        print(f"  clock drift {ppm} ppm between two syncs 10 s apart: {ppm * 1e-6 * 10 * 1e3:.2f} ms")
    for lag in (0.005, 0.03, 0.1):
        print(f"  stamp late by {1e3 * lag:3.0f} ms: at 0.4 rad/s the yaw is off by {math.degrees(0.4 * lag):.2f} deg, at 3 m that is {1e3 * 3 * 0.4 * lag:.0f} mm")


def wifi_exchange(rng, t, offset, processing=0.2e-3, base=1e-3, tail=2e-3, spike=0.05):
    """One sync at client time t: queueing delays with a long tail, both ways independent."""
    def way():
        return base + rng.exponential(tail) + (rng.uniform(0.02, 0.08) if rng.random() < spike else 0.0)
    t1 = t - offset(t) + way()
    t2 = t1 + processing
    t3 = t2 + way()
    return np.array([t, t1, t2, t3 + offset(t)])


def show_clock():
    print("10.2 clock sync over simulated Wi-Fi: 1 ms + exp(2 ms) each way, 5 % spikes of 20 to 80 ms, drift 30 ppm, every 10 s")
    one, mean, best, line = [], [], [], []
    for k in range(20):
        rng, model = np.random.default_rng(k), ClockModel()
        offset = lambda t, a=rng.uniform(-1, 1): a + 30e-6 * t                      # noqa: E731
        for n in range(60):
            t = 10.0 * n
            burst = np.array([wifi_exchange(rng, t + 0.1 * i, offset) for i in range(8)])
            o1, m, (b, rtt, tb) = clock_offset(burst[:1])[0], clock_offset(burst, best=False)[0], clock_offset(burst)
            model.add(b, rtt, tb)
            if n >= 8:
                late = t + 10.0                                 # worst moment: just before the next sync
                for store, est in ((one, o1), (mean, m), (best, b), (line, model.offset(late))):
                    store.append(1e3 * abs(est - offset(late)))
    for name, e in (("one exchange (repo A)", one), ("mean of 8", mean), ("smallest round trip of 8", best),
                    ("same, line through 8 syncs", line)):
        print(f"  {name:27s}: median {np.median(e):5.2f} ms, 95 % below {np.percentile(e, 95):5.2f} ms, worst {np.max(e):5.1f} ms")


def show_isr():
    print("10.2 encoder interrupts, repo A: 200 pulses per turn, one channel, both edges")
    for w in (3.64, 15.0):
        e = w / (2 * math.pi) * 400
        print(f"  wheel {w:5.2f} rad/s: {e:5.0f} edges/s, one every {1e6 / e:6.0f} us; two wheels in x4: {4 * e:.0f} interrupts/s, "
              f"{100 * 4 * e * 3e-6:.1f} % CPU at 3 us each")
    rng = np.random.default_rng(0)
    for rpm, ppr in ((143, 200), (6000, 500)):
        step = 60 / (rpm * ppr * 4)
        for block in (100e-6, 2e-3):
            lost = count_edges(200000, step, 0.001, block, rng)
            print(f"  {rpm:5d} rpm, {ppr} pulses, x4: edge every {1e6 * step:7.1f} us, interrupts masked {1e6 * block:5.0f} us now and then: "
                  f"{100 * lost:.3f} % of the edges lost")
    for f, bits in ((20000, 10), (20000, 11), (20000, 12), (1000, 16)):
        ok = f * 2 ** bits <= 80e6
        print(f"  LEDC {f} Hz with {bits} bits needs {f * 2 ** bits / 1e6:.1f} MHz of 80 MHz: {'ok' if ok else 'impossible'}, step {100 / 2 ** bits:.3f} %")
    print("  speed from ticks: one tick of jitter in T")
    for jitter in (50e-6, 1e-3):
        print(f"    loop at 50 Hz, period assumed 20 ms but {1e6 * jitter:.0f} us late: speed off by {100 * jitter / 0.02:.2f} %")


SECTIONS = dict(camera=show_camera, zhang=show_zhang, pnp=show_pnp, p3p=show_p3p, flat=show_flat, servo=show_servo, filter=show_filter,
                moving=show_moving, link=show_link, clock=show_clock, isr=show_isr)

if __name__ == "__main__":
    for name in sys.argv[1:] or SECTIONS:
        SECTIONS[name]()
