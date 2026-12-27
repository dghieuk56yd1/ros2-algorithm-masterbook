#!/usr/bin/env python3
"""Chapter 14 and lesson 11.1 (SLAM): log-odds occupancy grid, FastSLAM, pose graph optimization, loop closure, iterated EKF.

Run from the repo root to print every number used in the chapter (about 60 s):
    python3 docs/scripts/slam_occupancy_posegraph.py
    python3 docs/scripts/slam_occupancy_posegraph.py slam        # one section: grid rbpf graph sparse marginal loop
                                                                 # agree context slam lio imu
    python3 docs/scripts/slam_occupancy_posegraph.py --pgm DIR   # also write the maps as .pgm images
Units are SI (m, rad, s). T_ij maps coordinates from frame j to frame i. Twists are [v, w]. Requires numpy.
"""
import heapq
import math
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import lidar_scan as c3  # noqa: E402
import amcl_localization as c4  # noqa: E402
from se3_quaternion_slerp import exp_se3, exp_so3, hat, inv_se3, log_se3, make_t, matrix_from_rpy  # noqa: E402


G = 9.81                         # gravity [m/s^2]


# --8<-- [start:bresenham]
def bresenham(x0, y0, x1, y1):
    """Cells of the line from (x0, y0) to (x1, y1), both ends included. Integers only, all octants."""
    dx, dy = abs(x1 - x0), -abs(y1 - y0)
    sx, sy = 1 if x0 < x1 else -1, 1 if y0 < y1 else -1
    err, cells = dx + dy, [(x0, y0)]
    while (x0, y0) != (x1, y1):
        e2 = 2 * err
        if e2 >= dy:                                 # the line has moved on by one column
            err, x0 = err + dy, x0 + sx
        if e2 <= dx:                                 # ... and / or by one row
            err, y0 = err + dx, y0 + sy
        cells.append((x0, y0))
    return cells
# --8<-- [end:bresenham]


# --8<-- [start:grid]
def logit(p):
    return math.log(p / (1 - p))


class LogOddsGrid:
    """Occupancy grid that stores l = log(p / (1 - p)); l = 0 means unknown (prior 0.5)."""

    def __init__(self, shape=c4.SHAPE, res=c4.RES, origin=c4.ORIGIN, p_hit=0.7, p_miss=0.4, l_max=3.5):
        self.l, self.res, self.origin = np.zeros(shape), res, np.array(origin)
        self.l_hit, self.l_miss, self.l_max = logit(p_hit), logit(p_miss), l_max

    def cell(self, p):
        """World point(s) [m] -> integer (ix, iy)."""
        return np.floor((np.asarray(p) - self.origin) / self.res + 1e-6).astype(int)

    def integrate(self, pose, points, max_range=8.0):
        """One scan: pose (x, y, theta) of the sensor in the map, points in the sensor frame [m]."""
        start = tuple(int(v) for v in self.cell(pose[:2]))
        hits, misses = set(), set()
        for r, end in zip(np.hypot(*points.T), self.cell(c3.apply(pose, points))):
            ray = bresenham(*start, int(end[0]), int(end[1]))
            misses.update(ray[:-1])
            if r < max_range:                        # no echo: the ray is free, its end is not a wall
                hits.add(ray[-1])
        for cells, dl in ((misses - hits, self.l_miss), (hits, self.l_hit)):     # each cell once per scan
            c = np.array([k for k in cells if 0 <= k[0] < self.l.shape[1] and 0 <= k[1] < self.l.shape[0]], int)
            if len(c):
                self.l[c[:, 1], c[:, 0]] = np.clip(self.l[c[:, 1], c[:, 0]] + dl, -self.l_max, self.l_max)

    def probability(self):
        return 1 / (1 + np.exp(-self.l))

    def to_msg(self):
        """nav_msgs/OccupancyGrid data: -1 unknown, 0 to 100 occupied."""
        return np.where(self.l == 0, -1, np.round(100 * self.probability())).astype(np.int8)
# --8<-- [end:grid]


# --8<-- [start:fastslam]
def fastslam(n, odom, sightings, sigma_u, sigma_z, rng, start=(0.0, 0.0, 0.0)):
    """Rao-Blackwellized particle filter: n sampled paths, each with its own 2x2 EKF per landmark.

    odom: list of body increments (dx, dy, dth); sightings: per step a list of (id, range, bearing).
    Returns the weighted mean pose per step and how many different first-step ancestors are left.
    """
    ids = 1 + max(i for z in sightings for i, _, _ in z)
    x, w, origin = np.tile(np.array(start, float), (n, 1)), np.full(n, 1 / n), np.arange(n)
    mu, cov, seen = np.zeros((n, ids, 2)), np.zeros((n, ids, 2, 2)), np.zeros(ids, bool)
    Q, out = np.diag(np.square(sigma_z)), []
    for u, zs in zip(odom, sightings):
        x = np.column_stack(c3.compose(tuple(x.T), tuple((u + rng.normal(0, sigma_u, (n, 3))).T)))
        logw = np.log(w)
        for i, r, b in zs:
            a = x[:, 2] + b
            if not seen[i]:                          # first sighting: place the landmark with the inverse model
                mu[:, i] = x[:, :2] + r * np.stack([np.cos(a), np.sin(a)], axis=1)
                G = np.stack([np.cos(a), -r * np.sin(a), np.sin(a), r * np.cos(a)], axis=1).reshape(n, 2, 2)
                cov[:, i] = G @ Q @ G.transpose(0, 2, 1)
                continue
            d = mu[:, i] - x[:, :2]
            q = (d ** 2).sum(axis=1)
            nu = np.stack([r - np.sqrt(q), c4.wrap(b - np.arctan2(d[:, 1], d[:, 0]) + x[:, 2])], axis=1)
            H = np.stack([d[:, 0] / np.sqrt(q), d[:, 1] / np.sqrt(q), -d[:, 1] / q, d[:, 0] / q], axis=1).reshape(n, 2, 2)
            S = H @ cov[:, i] @ H.transpose(0, 2, 1) + Q
            K = cov[:, i] @ H.transpose(0, 2, 1) @ np.linalg.inv(S)
            mu[:, i] += np.einsum("nij,nj->ni", K, nu)
            cov[:, i] -= K @ S @ K.transpose(0, 2, 1)
            logw += -0.5 * np.einsum("ni,nij,nj->n", nu, np.linalg.inv(S), nu) - 0.5 * np.log(np.linalg.det(S))
        seen[[i for i, _, _ in zs]] = True
        w = np.exp(logw - logw.max())
        w /= w.sum()
        out.append(np.append(w @ x[:, :2], math.atan2(w @ np.sin(x[:, 2]), w @ np.cos(x[:, 2]))))
        if 1 / np.sum(w ** 2) < n / 2:               # effective sample size: resample only when needed
            k = np.minimum(np.searchsorted(np.cumsum(w), (rng.random() + np.arange(n)) / n), n - 1)
            x, mu, cov, origin, w = x[k], mu[k], cov[k], origin[k], np.full(n, 1 / n)
    return np.array(out), len(np.unique(origin))
# --8<-- [end:fastslam]


# --8<-- [start:graph]
SE2, SE3 = [0, 1, 5], [0, 1, 2, 3, 4, 5]             # active twist coordinates; planar poses use vx, vy, wz


def adjoint(T):
    """Ad(T): moves a twist [v, w] from the body frame to the parent frame of T."""
    R = T[:3, :3]
    return np.block([[R, hat(T[:3, 3]) @ R], [np.zeros((3, 3)), R]])


def jr_inv(xi):
    """Inverse right Jacobian of SE(3): Log(Exp(xi) Exp(d)) = xi + jr_inv(xi) d + O(d^2)."""
    K = hat(xi[3:])
    A = np.block([[K, hat(xi[:3])], [np.zeros((3, 3)), K]])
    A2 = A @ A
    return np.eye(6) + A / 2 + A2 / 12 - A2 @ A2 / 720 + A2 @ A2 @ A2 / 30240


def edge_error(Ti, Tj, Z):
    """e = Log(Z^-1 Ti^-1 Tj) and its Jacobians for Ti <- Ti Exp(di), Tj <- Tj Exp(dj)."""
    Tij = inv_se3(Ti) @ Tj
    e = log_se3(inv_se3(Z) @ Tij)
    Jj = jr_inv(e)
    return e, -Jj @ adjoint(inv_se3(Tij)), Jj


def robust(s2, kernel):
    """Cost rho(s^2) and weight d rho / d s^2 for the squared normalized error s^2."""
    name, c = kernel or ("none", 1.0)
    if name == "huber" and s2 > c * c:
        return 2 * c * math.sqrt(s2) - c * c, c / math.sqrt(s2)
    if name == "cauchy":
        return c * c * math.log1p(s2 / (c * c)), 1 / (1 + s2 / (c * c))
    return s2, 1.0


def cost(poses, edges, dof):
    total = 0.0
    for i, j, Z, info, kernel in edges:
        e = log_se3(inv_se3(Z) @ inv_se3(poses[i]) @ poses[j])[dof]
        total += robust(float(e @ info @ e), kernel)[0]
    return total


def linearize(poses, edges, dof):
    """Sparse H (only blocks of nodes that share an edge) and g for H dx = -g. Node 0 is fixed."""
    d = len(dof)
    H, g = {v: {v: np.zeros((d, d))} for v in range(1, len(poses))}, np.zeros((len(poses), d))
    for i, j, Z, info, kernel in edges:
        e, Ji, Jj = edge_error(poses[i], poses[j], Z)
        e, J = e[dof], {i: Ji[np.ix_(dof, dof)], j: Jj[np.ix_(dof, dof)]}
        W = robust(float(e @ info @ e), kernel)[1] * info
        free = [a for a in (i, j) if a]              # node 0 gets no equation, so its step stays 0
        for a in free:
            g[a] += J[a].T @ W @ e
            for b in free:
                H[a][b] = H[a].get(b, 0.0) + J[a].T @ W @ J[b]
    return H, g
# --8<-- [end:graph]


# --8<-- [start:sparse]
def min_degree(H):
    """Elimination order: always take the node with the fewest neighbours left."""
    nb = {v: set(row) - {v} for v, row in H.items()}
    order = []
    while nb:
        v = min(nb, key=lambda k: (len(nb[k]), k))
        for u in nb[v]:
            nb[u] |= nb[v]                           # eliminating v links all its neighbours: fill-in
            nb[u] -= {u, v}
        del nb[v]
        order.append(v)
    return order


def block_cholesky(H, order):
    """H = L L^T by blocks. Removing node v leaves the Schur complement on its neighbours."""
    A, L = {v: dict(row) for v, row in H.items()}, {}
    for v in order:
        row = A.pop(v)
        Lv = np.linalg.cholesky(row.pop(v))
        col = {u: np.linalg.solve(Lv, B).T for u, B in row.items()}
        L[v] = Lv, col
        for u in col:
            del A[u][v]
            for w in col:
                A[u][w] = A[u].get(w, 0.0) - col[u] @ col[w].T
    return L


def solve_cholesky(L, order, rhs):
    x = rhs.copy()
    for v in order:                                  # L y = rhs
        Lv, col = L[v]
        x[v] = np.linalg.solve(Lv, x[v])
        for u, B in col.items():
            x[u] -= B @ x[v]
    for v in reversed(order):                        # L^T x = y
        Lv, col = L[v]
        x[v] = np.linalg.solve(Lv.T, x[v] - sum((B.T @ x[u] for u, B in col.items()), np.zeros(len(x[v]))))
    return x
# --8<-- [end:sparse]


# --8<-- [start:optimize]
def optimize(poses, edges, dof=SE3, method="lm", iters=30, tol=1e-6):
    """Gauss-Newton or Levenberg-Marquardt. Returns poses and the cost after every accepted step."""
    poses, lam = [T.copy() for T in poses], 1e-4 if method == "lm" else 0.0
    H, g = linearize(poses, edges, dof)
    order, costs = min_degree(H), [cost(poses, edges, dof)]      # the pattern of H never changes
    for _ in range(iters):
        damped = {v: {u: B + lam * np.diag(np.diag(B)) if u == v else B for u, B in row.items()}
                  for v, row in H.items()}
        step = np.zeros((len(poses), 6))
        step[:, dof] = solve_cholesky(block_cholesky(damped, order), order, -g)
        new = [T @ exp_se3(d) for T, d in zip(poses, step)]      # update on the manifold
        c = cost(new, edges, dof)
        if method == "lm" and c > costs[-1]:         # worse: shorter step, closer to gradient descent
            lam *= 10
            if lam > 1e8:
                break
            continue
        poses, lam = new, lam / 10
        costs.append(c)
        if np.abs(step).max() < tol:
            break
        H, g = linearize(poses, edges, dof)
    return poses, costs
# --8<-- [end:optimize]


# --8<-- [start:marginal]
def marginalize(H, b, keep):
    """Gaussian x with H x = b (information form): the same form for x[keep], the rest integrated out."""
    drop = np.setdiff1d(np.arange(len(b)), keep)
    G = np.linalg.solve(H[np.ix_(drop, drop)], H[np.ix_(drop, keep)]).T
    return H[np.ix_(keep, keep)] - G @ H[np.ix_(drop, keep)], b[keep] - G @ b[drop]


def chain_sigma(sigmas, loop=None):
    """1 sigma of every position on a line of odometry steps; loop: sigma of an edge from the last one to 0."""
    s = np.cumsum(np.square(sigmas))
    return np.sqrt(s if loop is None else s - s**2 / (s[-1] + loop**2))
# --8<-- [end:marginal]


# --8<-- [start:consistency]
def chain(a, b):
    """Compose two uncertain transforms (T, 6x6 covariance on the right tangent space)."""
    A = adjoint(inv_se3(b[0]))
    return a[0] @ b[0], A @ a[1] @ A.T + b[1]


def reverse(a):
    A = adjoint(a[0])
    return inv_se3(a[0]), A @ a[1] @ A.T


def loop_distance(a, b, path, dof=SE2):
    """Squared Mahalanobis error of the cycle i -> j (loop a), j -> l (path), l -> k (loop b), k -> i (path)."""
    (i, j, za), (k, l, zb) = a, b
    T, S = chain(chain(chain(za, path(j, l)), reverse(zb)), path(k, i))
    e = log_se3(T)[dof]
    return float(e @ np.linalg.solve(S[np.ix_(dof, dof)], e))


def largest_consistent(loops, path, gate=16.3):
    """Indices of the largest set of loops that agree pairwise (exact search, fine for some tens of loops)."""
    ok = [{b for b in range(len(loops)) if b != a and loop_distance(loops[a], loops[b], path) < gate}
          for a in range(len(loops))]
    best = []

    def grow(chosen, left):                          # Bron-Kerbosch without pivoting
        nonlocal best
        if len(chosen) > len(best):
            best = chosen
        for v in sorted(left):
            if len(chosen) + len(left) <= len(best):
                return
            grow(chosen + [v], left & ok[v])
            left = left - {v}

    grow([], set(range(len(loops))))
    return best
# --8<-- [end:consistency]


# --8<-- [start:correlative]
class Correlative:
    """Exhaustive scan matching against a smeared raster, made fast by branch and bound."""

    def __init__(self, points, res=0.05, sigma=0.05, levels=4, margin=2.0):
        self.res, pad = res, margin + res * 2 ** levels
        self.origin = points.min(axis=0) - pad
        shape = np.ceil((points.max(axis=0) - points.min(axis=0) + 2 * pad) / res).astype(int) + 1
        base, k = np.zeros(shape), math.ceil(3 * sigma / res)
        c = np.floor((points - self.origin) / res).astype(int)
        for a in range(-k, k + 1):                   # Gaussian bump around every point, combined with max
            for b in range(-k, k + 1):
                v = math.exp(-0.5 * (a * a + b * b) * (res / sigma) ** 2)
                np.maximum.at(base, (c[:, 0] + a, c[:, 1] + b), v)
        self.levels = [base]                         # level h: maximum over 2^h x 2^h cells
        for h in range(levels):
            m, s = self.levels[-1], 2 ** h
            q = np.pad(m, ((0, s), (0, s)))
            self.levels.append(np.maximum.reduce([m, q[s:, :-s], q[:-s, s:], q[s:, s:]]))

    def bound(self, h, cells, offsets):
        """Mean raster value of all points for each offset; at level h an upper bound for 2^h x 2^h offsets."""
        i = cells[None] + offsets[:, None]
        ok = ((i >= 0) & (i < self.levels[h].shape)).all(axis=2)
        i = np.where(ok[..., None], i, 0)
        return np.where(ok, self.levels[h][i[..., 0], i[..., 1]], 0.0).mean(axis=1)

    def match(self, p, guess, window=1.0, angle=math.radians(20), step=math.radians(1), exhaustive=False):
        """Best pose in a window around `guess`. Returns pose, score and the number of scores computed."""
        half, top = round(window / self.res), 0 if exhaustive else len(self.levels) - 1
        angles = guess[2] + step * np.arange(-round(angle / step), round(angle / step) + 1)
        cells = [np.floor((c3.apply((*guess[:2], a), p) - self.origin) / self.res).astype(int) for a in angles]
        first = np.arange(-half, half + 1, 2 ** top)
        grid = np.stack(np.meshgrid(first, first, indexing="ij"), axis=-1).reshape(-1, 2)
        heap, count = [], 0
        for k, c in enumerate(cells):
            s = self.bound(top, c, grid)
            heap += [(-v, top, k, int(ox), int(oy)) for v, (ox, oy) in zip(s, grid)]
            count += len(grid)
        heapq.heapify(heap)
        while True:
            s, h, k, ox, oy = heapq.heappop(heap)    # highest upper bound first
            if h == 0:                               # a real score that beats every remaining bound
                return np.array([guess[0] + ox * self.res, guess[1] + oy * self.res, angles[k]]), -s, count
            child = np.array([(ox + a, oy + b) for a in (0, 2 ** (h - 1)) for b in (0, 2 ** (h - 1))
                              if ox + a <= half and oy + b <= half])
            for v, (a, b) in zip(self.bound(h - 1, cells[k], child), child):
                heapq.heappush(heap, (-v, h - 1, k, int(a), int(b)))
            count += len(child)
# --8<-- [end:correlative]


# --8<-- [start:context]
def scan_context(points, rings=20, sectors=60, r_max=80.0):
    """Polar image of a 3D scan: the highest point of every ring / sector bin."""
    r, a = np.hypot(points[:, 0], points[:, 1]), np.arctan2(points[:, 1], points[:, 0]) % (2 * math.pi)
    ok = r < r_max
    D = np.zeros((rings, sectors))
    np.maximum.at(D, ((r[ok] / r_max * rings).astype(int), (a[ok] / (2 * math.pi) * sectors).astype(int) % sectors),
                  points[ok, 2])
    return D


def context_distance(A, B):
    """Smallest mean cosine distance over all column shifts, and that shift (= yaw difference in sectors)."""
    na, nb = np.linalg.norm(A, axis=0), np.linalg.norm(B, axis=0)
    best = min((1 - np.mean([A[:, c] @ B[:, (c + s) % B.shape[1]] / (na[c] * nb[(c + s) % B.shape[1]])
                             for c in range(A.shape[1]) if na[c] * nb[(c + s) % B.shape[1]] > 0] or [0]), s)
               for s in range(B.shape[1]))
    return best


def ring_key(D):
    """Mean of each ring: unchanged when the sensor turns, so it can go into a k-d tree."""
    return D.mean(axis=1)
# --8<-- [end:context]


# --8<-- [start:slam]
def slam_front_end(drive, seed=0, min_d=0.2, min_a=0.1, every=8, gap=40, radius=3.0, min_score=0.6):
    """Keyframes, odometry edges and verified loop edges. Returns poses, scans, edges, true poses, loops."""
    keys, scans, truth, edges, loops = [], [], [], [], []
    for t, p in c4.scans(drive, "deskewed", seed):
        o = drive.odom_at(t)
        if keys:
            u = c3.compose(c3.invert(keys[-1]), o)
            if math.hypot(u[0], u[1]) < min_d and abs(c4.wrap(u[2])) < min_a:
                continue
            s = np.array([0.02 * math.hypot(u[0], u[1]) + 0.002, 0.005, 0.03 * abs(c4.wrap(u[2])) + 0.002])
            edges.append((len(keys) - 1, len(keys), planar(u), np.diag(1 / s ** 2), None))
        keys.append(o)
        scans.append(c3.apply(c3.MOUNT, p)[::3])     # 120 points in base_footprint
        truth.append(drive.true_at(t))
    poses = [planar(k) for k in keys]
    for j in range(gap, len(keys), every):
        est, _ = optimize(poses[:j + 1], [e for e in edges if e[1] <= j], SE2)          # current best estimate
        d = [np.linalg.norm(est[i][:2, 3] - est[j][:2, 3]) for i in range(j - gap + 1)]
        i = int(np.argmin(d))
        if d[i] > radius:
            continue
        near = [k for k in range(max(0, i - 3), i + 4)]                                 # small local map
        ref = np.concatenate([c3.apply(pose2(inv_se3(est[i]) @ est[k]), scans[k]) for k in near])
        guess = pose2(inv_se3(est[i]) @ est[j])
        z, score, _ = Correlative(ref).match(scans[j], guess, window=0.6)
        if score >= min_score:
            loops.append((i, j, score))
            edges.append((i, j, planar(z), np.diag([1 / 0.03 ** 2, 1 / 0.03 ** 2, 1 / math.radians(1) ** 2]), None))
    return poses, scans, edges, truth, loops
# --8<-- [end:slam]


def planar(p):
    """(x, y, theta) -> 4x4."""
    c, s = math.cos(p[2]), math.sin(p[2])
    return make_t(np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]]), [p[0], p[1], 0])


def pose2(T):
    return np.array([T[0, 3], T[1, 3], math.atan2(T[1, 0], T[0, 0])])


# --8<-- [start:imustate]
def imu_step(state, gyro, acc, dt):
    """One IMU step of state (R, p, v, bg, ba, g) and F: d(error next) / d(error).

    Error order: theta (right, body frame), p, v, bg, ba, g. Gyro rad/s, accelerometer m/s^2.
    """
    R, p, v, bg, ba, g = state
    w, a = (gyro - bg) * dt, acc - ba
    dv, F = (R @ a + g) * dt, np.eye(18)
    W = hat(w)
    F[0:3, 0:3] = exp_so3(-w)
    F[0:3, 9:12] = -dt * (np.eye(3) - W / 2 + W @ W / 6)                                # right Jacobian, small |w|
    F[6:9, 0:3], F[6:9, 12:15], F[6:9, 15:18] = -R @ hat(a) * dt, -R * dt, np.eye(3) * dt
    F[3:6] += F[6:9] * dt / 2                        # p moves with the mean of the old and new velocity
    F[3:6, 6:9] = np.eye(3) * dt
    return (R @ exp_so3(w), p + v * dt + dv * dt / 2, v + dv, bg, ba, g), F
# --8<-- [end:imustate]


# --8<-- [start:iekf]
def iterated_ekf(T0, P, p, n, d, sigma, iters=5, tol=1e-6):
    """Pose update from point-to-plane residuals n . (T p) + d, prior N(T0, P) on the right tangent space.

    The gain inverts a 6x6 matrix whatever the number of points. iters=1 is the plain EKF.
    """
    T, used = T0.copy(), 0
    for used in range(1, iters + 1):
        R = T[:3, :3]
        r = np.einsum("ni,ni->n", n, p @ R.T + T[:3, 3]) + d
        nb = n @ R                                   # plane normals in the body frame
        H = np.hstack([nb, np.cross(p, nb)])         # d r / d [v, w]
        dx0 = log_se3(inv_se3(T0) @ T)               # how far this iterate is from the prior
        Ji = np.linalg.inv(jr_inv(dx0))
        Pk = Ji @ P @ Ji.T
        K = np.linalg.solve(H.T @ H / sigma ** 2 + np.linalg.inv(Pk), H.T / sigma ** 2)
        step = -K @ r - (np.eye(6) - K @ H) @ Ji @ dx0
        T = T @ exp_se3(step)
        if np.abs(step).max() < tol:
            break
    return T, (np.eye(6) - K @ H) @ Pk, used
# --8<-- [end:iekf]


# ---------------------------------------------------------------- experiments behind the chapter's numbers
def deg(x):
    return np.degrees(x)


def show_grid():
    print("11.1 log-odds")
    print(f"  l_hit {logit(0.7):+.4f}, l_miss {logit(0.4):+.4f}; Bresenham (0,0)->(5,2): {bresenham(0, 0, 5, 2)}")
    l, row = 0.0, []
    for z in "hhmhm":
        l += logit(0.7) if z == "h" else logit(0.4)
        row.append(f"{z}: l={l:+.3f} p={1 / (1 + math.exp(-l)):.3f}")
    print("  one cell:", "; ".join(row))

    def product(p, ps):                              # Bayes with probabilities, normalized every time
        a, b = p * ps, (1 - p) * (1 - ps)
        return a / (a + b)
    for kind in (np.float32, np.float64):
        p, n = kind(0.5), 0
        while p < 1 and n < 1000:
            p, n = product(p, kind(0.7)), n + 1
        q = p
        for _ in range(1000):
            q = product(q, kind(0.4))
        print(f"  {kind.__name__}: probability reaches exactly 1 after {n} hits; after 1000 misses it is {q}")
    l = 3.5
    n = next(k for k in range(1, 100) if 3.5 + k * logit(0.4) < 0)
    print(f"  clamped at 3.5 (p = {1 / (1 + math.exp(-3.5)):.3f}): free again after {n} misses; "
          f"unclamped after 200 hits it needs {math.ceil(200 * logit(0.7) / -logit(0.4))}")
    print("  person stood in a cell for some scans, then left. Scans until the cell is free again:")
    for hits in (2, 5, 20):
        lo = next(k for k in range(1, 9999) if min(hits * logit(0.7), 3.5) + k * logit(0.4) < 0)
        k_repo = next(k for k in range(9999) if hits / (2 * hits + k) <= 0.1)
        carto = next(k for k in range(1, 9999) if min(hits * logit(0.55), logit(0.9)) + k * logit(0.49) < 0)
        print(f"    {hits:2d} hits: log-odds {lo}, Karto ratio with threshold 0.1 (repo A) {k_repo}, Cartographer 0.55/0.49 {carto}")
    print(f"  Cartographer: odds hit {0.55 / 0.45:.4f}, miss {0.49 / 0.51:.4f}, hits from 0.5 to 0.9: "
          f"{math.ceil(math.log(9) / math.log(0.55 / 0.45))}")


def landmark_world(seed, laps=2):
    """Circle of radius 3 m between 12 landmarks. Odometry noise per 0.25 m step."""
    rng = np.random.default_rng(seed)
    a = np.linspace(0, 2 * np.pi, 12, endpoint=False)
    marks = np.stack([(3 + 1.5 * (-1) ** np.arange(12)) * np.cos(a), 3 + (3 + 1.5 * (-1) ** np.arange(12)) * np.sin(a)], axis=1)
    n = laps * 76
    u = c3.twist_motion(0.25, 2 * math.pi / 76, 1.0)
    pose, truth, odom, seen = (0.0, 0.0, 0.0), [], [], []
    for _ in range(n):
        pose = c3.compose(pose, u)
        truth.append(pose)
        odom.append(np.array(u) + rng.normal(0, (0.02, 0.005, math.radians(1.5))))
        d = marks - pose[:2]
        r, b = np.hypot(*d.T), c4.wrap(np.arctan2(d[:, 1], d[:, 0]) - pose[2])
        seen.append([(i, r[i] + rng.normal(0, 0.05), c4.wrap(b[i] + rng.normal(0, math.radians(1))))
                     for i in np.flatnonzero((r < 2.5) & (np.abs(b) < np.pi / 2))])
    return np.array(truth), odom, seen


def rbpf_run(args):
    n, seed = args
    truth, odom, seen = landmark_world(seed)
    if n == 0:                                       # odometry alone
        p, out = (0.0, 0.0, 0.0), []
        for u in odom:
            p = c3.compose(p, tuple(u))
            out.append(p)
        est, left = np.array(out), 1
    else:
        est, left = fastslam(n, odom, seen, (0.02, 0.005, math.radians(1.5)), (0.05, math.radians(1)),
                             np.random.default_rng(100 + seed))
    e = np.hypot(*(est - truth)[:, :2].T)
    return math.sqrt(np.mean(e[76:] ** 2)), left


def show_rbpf(seeds=12):
    print("14.3 FastSLAM, 12 landmarks, 2 laps of a 3 m circle, second lap rms position error")
    with ProcessPoolExecutor() as pool:
        for n in (0, 1, 10, 100, 1000):
            r = np.array(list(pool.map(rbpf_run, [(n, s) for s in range(seeds)])))
            name = "odometry" if n == 0 else f"{n} particles"
            print(f"  {name:15s} {r[:, 0].mean() * 1e3:6.0f} mm (worst {r[:, 0].max() * 1e3:.0f}); "
                  f"ancestors left after 2 laps: {np.median(r[:, 1]):.0f}")
    print(f"  grid per particle: 100 x 141 cells x 4 B = {100 * 141 * 4 / 1e3:.0f} kB; 1000 x 1000 cells, 30 particles: "
          f"{1000 * 1000 * 4 * 30 / 1e6:.0f} MB")


def loop_3d(n=24, seed=0):
    """Closed 3D path (circle with height and tilt), odometry edges with noise, one loop edge."""
    rng = np.random.default_rng(seed)
    a = 2 * math.pi * np.arange(n) / n
    truth = [make_t(matrix_from_rpy(0.1 * math.sin(t), 0.1 * math.cos(t), t + math.pi / 2),
                    [5 * math.cos(t), 5 * math.sin(t), math.sin(2 * t)]) for t in a]
    truth = [inv_se3(truth[0]) @ T for T in truth]
    s = np.array([0.03, 0.03, 0.03, 0.01, 0.01, 0.02])
    info, poses, edges = np.diag(1 / s ** 2), [np.eye(4)], []
    for i in range(n - 1):
        Z = inv_se3(truth[i]) @ truth[i + 1] @ exp_se3(rng.normal(0, s))
        edges.append((i, i + 1, Z, info, None))
        poses.append(poses[-1] @ Z)
    sl = np.array([0.02, 0.02, 0.02, 0.005, 0.005, 0.005])
    edges.append((n - 1, 0, inv_se3(truth[-1]) @ truth[0] @ exp_se3(rng.normal(0, sl)), np.diag(1 / sl ** 2), None))
    return truth, poses, edges


def position_rms(poses, truth):
    return math.sqrt(np.mean([np.sum((T[:3, 3] - (t[:3, 3] if np.ndim(t) == 2 else (*t[:2], 0))) ** 2)
                              for T, t in zip(poses, truth)]))


def show_graph():
    print("14.4 pose graph")
    # 1D example: x0 = 0, odometry +1.0, +1.0, +1.1 (sigma 0.1), loop x3 - x0 = 2.8 (sigma 0.05)
    A = np.array([[1, 0, 0], [-1, 1, 0], [0, -1, 1], [0, 0, 1.0]])
    z, w = np.array([1.0, 1.0, 1.1, 2.8]), np.diag([100, 100, 100, 400.0])
    H, g = A.T @ w @ A, A.T @ w @ z
    x = np.linalg.solve(H, g)
    print(f"  1D chain: H = {H.tolist()}, right side {g.round(1).tolist()}, x = {x.round(4).tolist()}, "
          f"residuals {(A @ x - z).round(4).tolist()}")
    S = H[1:, 1:] - np.outer(H[1:, 0], H[0, 1:]) / H[0, 0]
    print(f"  eliminate x1 by hand: Schur complement {S.tolist()}, right side {(g[1:] - H[1:, 0] * g[0] / H[0, 0]).tolist()}")
    truth, poses, edges = loop_3d()
    gn, c1 = optimize(poses, edges, SE3, "gn")
    lm, c2 = optimize(poses, edges, SE3, "lm")
    print(f"  SE(3) loop, 24 poses: rms {position_rms(poses, truth) * 1e3:.0f} mm -> {position_rms(gn, truth) * 1e3:.0f} mm; "
          f"end pose {np.linalg.norm(poses[-1][:3, 3] - truth[-1][:3, 3]) * 1e3:.0f} -> {np.linalg.norm(gn[-1][:3, 3] - truth[-1][:3, 3]) * 1e3:.0f} mm")
    print("    Gauss-Newton cost:", [float(f"{c:.4g}") for c in c1], "LM:", [float(f"{c:.4g}") for c in c2])
    with ProcessPoolExecutor() as pool:
        for move, turn in ((1, 0.3), (3, 1.0), (5, 3.0)):
            r = np.array(list(pool.map(random_start, [(s, move, turn) for s in range(24)])))
            print(f"    start off by {move} m, {turn} rad per axis: same minimum GN {r[:, 0].mean():.0%}, LM {r[:, 1].mean():.0%}; "
                  f"runs where the cost went up at least once GN {r[:, 2].mean():.0%}, LM {r[:, 3].mean():.0%}")


def random_start(args):
    seed, move, turn = args
    rng, (truth, poses, edges) = np.random.default_rng(seed), loop_3d()
    best = optimize(poses, edges, SE3)[1][-1]
    bad = [np.eye(4)] + [exp_se3(np.r_[rng.normal(0, move, 3), rng.normal(0, turn, 3)]) @ T for T in truth[1:]]
    c = [optimize(bad, edges, SE3, m, iters=60)[1] for m in ("gn", "lm")]
    return [abs(k[-1] - best) < 1e-3 for k in c] + [bool(np.any(np.diff(k) > 1e-9)) for k in c]


def chain_graph(n, loops):
    I = np.eye(6)
    H = {v: {v: 4 * I.copy()} for v in range(n)}
    for i, j in [(k, k + 1) for k in range(n - 1)] + loops:
        H[i][j], H[j][i] = -I, -I
        H[i][i] = H[i][i] + 2 * I
        H[j][j] = H[j][j] + 2 * I
    return H


def show_sparse():
    print("14.4 sparsity: blocks 6x6 in the lower triangle")
    rng = np.random.default_rng(0)
    for n, m in ((100, 5), (400, 20), (1000, 50)):
        loops = [(int(a), int(b)) for a, b in np.sort(rng.integers(0, n, (m, 2))) if b - a > 1]
        H = chain_graph(n, loops)
        b, out = rng.normal(size=(n, 6)), []
        for order in (list(range(n)), min_degree(H)):
            t = time.perf_counter()
            L = block_cholesky(H, order)
            x = solve_cholesky(L, order, b)
            t = time.perf_counter() - t
            res = max(np.abs(sum(B @ x[u] for u, B in H[v].items()) - b[v]).max() for v in H)
            out.append((sum(1 + len(c) for _, c in L.values()), t, res))
        h = sum(len(r) for r in H.values())
        t = time.perf_counter()
        D = np.zeros((6 * n, 6 * n))
        for v, r in H.items():
            for u, B in r.items():
                D[6 * v:6 * v + 6, 6 * u:6 * u + 6] = B
        np.linalg.cholesky(D)
        t = time.perf_counter() - t
        print(f"  {n:4d} poses, {len(loops)} loops: H {(h + n) // 2} blocks, L in time order {out[0][0]}, "
              f"L min degree {out[1][0]}, dense {n * (n + 1) // 2}; seconds {out[0][1]:.3f} / {out[1][1]:.3f} / dense LAPACK {t:.3f}; "
              f"residual {max(o[2] for o in out):.0e}")


def false_loop_run(args):
    seed, name, c = args
    truth, poses, edges = square_graph(seed)
    k = None if name == "none" else (name, c)
    edges = [(*e[:4], k if abs(e[0] - e[1]) > 1 else None) for e in edges]
    out, _ = optimize(poses, edges, SE2, iters=60)
    e, _, _ = edge_error(out[edges[-1][0]], out[edges[-1][1]], edges[-1][2])
    s2 = float(e[SE2] @ edges[-1][3] @ e[SE2])
    return position_rms(out, truth), robust(s2, k)[1], position_rms(poses, truth)


def square_graph(seed, false=True):
    """2 laps of a 5 m square, 1 m steps, 5 true loop edges and one false one (last)."""
    rng = np.random.default_rng(seed)
    truth, edges, p = [np.zeros(3)], [], (0.0, 0.0, 0.0)
    for lap in range(2):
        for side in range(4):
            for k in range(5):
                p = c3.compose(p, (1.0, 0.0, math.pi / 2 if k == 4 else 0.0))
                truth.append(np.array(p))
    s, info = np.array([0.03, 0.03, 0.02]), np.diag(1 / np.array([0.03, 0.03, 0.02]) ** 2)
    poses = [np.eye(4)]
    for i in range(len(truth) - 1):
        z = planar(c3.compose(c3.invert(truth[i]), truth[i + 1])) @ planar(rng.normal(0, s))
        edges.append((i, i + 1, z, info, None))
        poses.append(poses[-1] @ z)
    for i in (0, 4, 8, 12, 16):
        z = planar(c3.compose(c3.invert(truth[i]), truth[i + 20])) @ planar(rng.normal(0, s))
        edges.append((i, i + 20, z, info, None))
    if false:                                        # "node 30 is where node 2 was": 5 m apart in reality
        edges.append((2, 30, planar((0.0, 0.0, 0.0)), info, None))
    return truth, poses, edges


def show_loop(seeds=12):
    print("14.5 correlative matching with branch and bound")
    drive = c4.Drive(laps=1, v_err=0.0, w_err=0.0)
    s = [(drive.true_at(t), c3.apply(c3.MOUNT, p)[::3]) for t, p in c4.scans(drive)]
    (ta, a), (tb, b) = s[0], s[40]
    true = np.array(c3.compose(c3.invert(ta), tb))
    m = Correlative(a)
    guess = true + [1.22, -1.03, math.radians(38.4)]
    for name, ex in (("exhaustive", True), ("branch and bound", False)):
        t = time.perf_counter()
        z, score, count = m.match(b, guess, window=1.6, angle=math.radians(45), exhaustive=ex)
        print(f"  {name:16s}: error {1e3 * np.hypot(*(z - true)[:2]):.0f} mm {deg(abs(z[2] - true[2])):.2f} deg, score {score:.3f}, "
              f"{count} scores, {time.perf_counter() - t:.2f} s")
    import estimation_ekf2d as e
    for name, start in (("the same guess", guess), ("the correlative result", z)):
        T, it, _ = e.register(b, a, start, "plane")
        d, g = e.pose_error(T, true)
        print(f"  point-to-plane ICP from {name}: {1e3 * d:.0f} mm, {deg(g):.1f} deg after {it} iterations")
    print("14.5 one false loop among 5 true ones (square, 2 laps, 41 poses)")
    jobs = [("none", 0), ("huber", 1.345), ("cauchy", 2.385), ("huber", 0.1), ("cauchy", 0.5)]
    with ProcessPoolExecutor() as pool:
        r = np.array(list(pool.map(false_loop_run, [(s, *j) for j in jobs for s in range(seeds)]))).reshape(len(jobs), seeds, 3)
    for j, x in zip(jobs, r):
        print(f"  {j[0]:7s} c={j[1]:<5}: rms {x[:, 0].mean() * 1e3:6.0f} mm, worst {x[:, 0].max() * 1e3:6.0f}, weight of the false edge {x[:, 1].mean():.1e}")
    clean = []
    for s in range(seeds):
        truth, poses, edges = square_graph(s, false=False)
        clean.append(position_rms(optimize(poses, edges, SE2)[0], truth))
    print(f"  without the false loop: {1e3 * np.mean(clean):.0f} mm; odometry alone {1e3 * r[0, :, 2].mean():.0f} mm")
    truth, poses, edges = square_graph(0)
    good, _ = optimize(poses, edges[:-1], SE2)
    for name, est in (("odometry", poses), ("graph without it", good)):
        e, _, _ = edge_error(est[2], est[30], edges[-1][2])
        print(f"  chi^2 of the false edge against {name}: {float(e[SE2] @ edges[-1][3] @ e[SE2]):.0f} (3 dof, 99.9 % = 16.3)")


def show_marginal():
    print("14.4 marginalization on the 4-pose example, x0 = 0 fixed")
    H, b = np.array([[200.0, -100, 0], [-100, 200, -100], [0, -100, 500]]), np.array([0.0, -10, 1230])
    x, P = np.linalg.solve(H, b), np.linalg.inv(H)
    Hm, bm = marginalize(H, b, [1, 2])
    print(f"  all: x = {x.round(4)}, sigma = {np.sqrt(np.diag(P)).round(4)}")
    print(f"  x1 integrated out: H = {Hm.tolist()}, x = {np.linalg.solve(Hm, bm).round(4)}, "
          f"sigma = {np.sqrt(np.diag(np.linalg.inv(Hm))).round(4)}")
    C = np.linalg.inv(H[1:, 1:])
    print(f"  x1 row and column just deleted: sigma = {np.sqrt(np.diag(C)).round(4)}")
    print("14.4 uncertainty along 100 odometry steps of sigma 2 cm")
    free, closed = chain_sigma([0.02] * 100), chain_sigma([0.02] * 100, loop=0.02)
    print("  step 25, 50, 75, 100: without loop "
          + ", ".join(f"{1e3 * free[k - 1]:.0f}" for k in (25, 50, 75, 100)) + " mm; with loop "
          + ", ".join(f"{1e3 * closed[k - 1]:.0f}" for k in (25, 50, 75, 100)) + " mm")


def lift(sigma):
    """6x6 covariance of a planar transform from its (x, y, yaw) sigmas."""
    cov = 1e-12 * np.eye(6)
    cov[np.ix_(SE2, SE2)] += np.diag(np.square(sigma))
    return cov


def false_set_run(args):
    """rms error with no kernel, Huber, Cauchy, largest consistent set, odometry; kept true and false loops."""
    seed, yaw_noise, n_true, n_false = args
    rng, truth = np.random.default_rng(seed), square_graph(0, false=False)[0]
    rel = lambda i, j: planar(c3.compose(c3.invert(truth[i]), truth[j]))                    # noqa: E731
    odo, loop = np.array([0.03, 0.03, yaw_noise]), np.array([0.03, 0.03, 0.02])
    poses, steps = [np.eye(4)], []
    for i in range(40):
        steps.append((i, i + 1, rel(i, i + 1) @ planar(rng.normal(0, odo)), np.diag(1 / odo**2), None))
        poses.append(poses[-1] @ steps[-1][2])
    loops = [(i, i + 20, rel(i, i + 20) @ planar(rng.normal(0, loop))) for i in (0, 4, 8, 12, 16)[:n_true]]
    loops += [(i, i + 25, planar(rng.normal(0, loop))) for i in (1, 6, 11)[:n_false]]       # really 5 m apart

    def path(i, j):
        if i > j:
            return reverse(path(j, i))
        x = (np.eye(4), np.zeros((6, 6)))
        for k in range(i, j):
            x = chain(x, (steps[k][2], lift(odo)))
        return x

    def solve(chosen, kernel):
        edges = steps + [(*e, np.diag(1 / loop**2), kernel) for e in chosen]
        return position_rms(optimize(poses, edges, SE2, iters=80)[0], truth)

    keep = largest_consistent([(i, j, (Z, lift(loop))) for i, j, Z in loops], path)
    return [solve(loops, k) for k in (None, ("huber", 1.345), ("cauchy", 2.385))] + [
        solve([loops[k] for k in keep], None), position_rms(poses, truth),
        sum(k < n_true for k in keep), sum(k >= n_true for k in keep)]


def show_agree(seeds=12):
    print("14.5 false loops that agree with each other (a row of equal shelves), square, 2 laps")
    with ProcessPoolExecutor() as pool:
        for case in ((0.02, 5, 3), (0.05, 3, 3), (0.15, 3, 3), (0.02, 2, 3)):
            r = np.array(list(pool.map(false_set_run, [(s, *case) for s in range(seeds)])))
            cell = [f"{name} {1e3 * r[:, k].mean():.0f} ({1e3 * r[:, k].max():.0f})"
                    for k, name in enumerate(("no kernel", "Huber", "Cauchy", "consistent set", "odometry"))]
            print(f"  yaw noise {case[0]} rad per step, {case[1]} true, {case[2]} false: rms (worst) mm: " + ", ".join(cell)
                  + f"; kept {r[:, 5].mean():.1f} true, {r[:, 6].mean():.1f} false")


def city(seed):
    """Fake 3D scan world: 160 vertical columns, 1 to 15 m high, no occlusion."""
    rng = np.random.default_rng(seed)
    return np.column_stack([rng.uniform(-90, 90, (160, 2)), rng.uniform(1, 15, 160)])


def scan_3d(world, x, y, yaw, rng):
    c, s = math.cos(yaw), math.sin(yaw)
    d = world[:, :2] - (x, y)
    xy = np.column_stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]])
    z = np.linspace(0.2, 1, 8)
    p = np.concatenate([np.column_stack([xy + rng.normal(0, 0.3, xy.shape), world[:, 2] * k]) for k in z])
    return p[np.hypot(p[:, 0], p[:, 1]) < 80]


def show_context():
    print("14.5 Scan Context, 20 rings x 60 sectors")
    rng = np.random.default_rng(0)
    places = [(city(s), scan_context(scan_3d(city(s), 0, 0, 0, rng))) for s in range(30)]
    q = scan_context(scan_3d(places[7][0], 0.5, -0.5, math.radians(120), rng))
    d = [context_distance(q, D) for _, D in places]
    k = np.array([np.linalg.norm(ring_key(q) - ring_key(D)) for _, D in places])
    order = np.argsort([v[0] for v in d])
    print(f"  revisit of place 7, 0.7 m off and turned by 120 deg: best {order[0]} distance {d[order[0]][0]:.3f} "
          f"shift {d[order[0]][1]} sectors = {d[order[0]][1] * 6} deg; runner-up {order[1]} distance {d[order[1]][0]:.3f}")
    print(f"  ring key alone ranks place 7 at position {int(np.argsort(k).tolist().index(7)) + 1} of 30")
    for off in (1, 3, 5, 10):
        q = scan_context(scan_3d(places[7][0], off, 0, 0, rng))
        print(f"    {off:2d} m beside the old path: distance {context_distance(q, places[7][1])[0]:.3f}")


def map_scores(grid, truth):
    """Occupied cells: how many, and the share that lies within one cell of a real wall."""
    occ = np.argwhere(grid.l > 0)
    wall = np.argwhere(truth)
    d = np.sqrt(((occ[:, None] - wall[None]) ** 2).sum(axis=2)).min(axis=1)
    return len(occ), float(np.mean(d <= 1.5))


def build_map(poses, scans):
    g = LogOddsGrid()
    for T, p in zip(poses, scans):
        base = pose2(T)
        sensor = c3.compose(base, c3.MOUNT)
        g.integrate(sensor, c3.apply(c3.invert(c3.MOUNT), p))
    return g


def show_slam(folder=None):
    print("14.8 whole pipeline: room of chapter 9, 2 laps, odometry errors 2 % and 3 %")
    drive = c4.Drive(laps=2, noise=0.1)
    poses, scans, edges, truth, loops = slam_front_end(drive)
    t = time.perf_counter()
    opt, costs = optimize(poses, edges, SE2)
    t = time.perf_counter() - t
    print(f"  {len(poses)} keyframes, {len(edges) - len(loops)} odometry edges, {len(loops)} loop edges "
          f"(scores {min(s for *_, s in loops):.2f} to {max(s for *_, s in loops):.2f}); cost {costs[0]:.0f} -> {costs[-1]:.1f} "
          f"in {len(costs) - 1} steps, {t:.2f} s")
    walls = c4.grid_map()
    maps = {}
    for name, est in (("odometry", poses), ("pose graph", opt), ("true poses", [planar(p) for p in truth])):
        g = maps[name] = build_map(est, scans)
        n, share = map_scores(g, walls)
        print(f"    {name:10s}: position rms {position_rms(est, truth) * 1e3:5.0f} mm, last {np.hypot(*(pose2(est[-1]) - truth[-1])[:2]) * 1e3:5.0f} mm; "
              f"{n} occupied cells (walls: {walls.sum()}), {100 * share:.0f} % within one cell of a wall")
    if folder:
        Path(folder).mkdir(parents=True, exist_ok=True)
        for name, g in maps.items():
            img = np.where(g.l == 0, 205, np.round(254 * (1 - g.probability()))).astype(np.uint8)[::-1]
            f = Path(folder) / (name.replace(" ", "_") + ".pgm")
            f.write_bytes(f"P5 {img.shape[1]} {img.shape[0]} 255\n".encode() + img.tobytes())
            print("    wrote", f)


def lidar_planes(T, m, rng, sigma):
    """m points on the 6 faces of a 10 x 8 x 3 m hall seen from T, in the body frame, with plane parameters."""
    n = np.repeat(np.vstack([np.eye(3), -np.eye(3)]), m // 6 + 1, axis=0)[:m]
    half = np.array([5.0, 4.0, 1.5])
    w = rng.uniform(-half, half, (m, 3))
    w = np.where(np.abs(n) > 0, -n * half, w)        # n . x + d = 0 with d = |n . half|
    return (w + rng.normal(0, sigma, (m, 3)) - T[:3, 3]) @ T[:3, :3], n, np.abs(n @ half)


def show_lio():
    print("14.7 iterated EKF with point-to-plane residuals")
    rng = np.random.default_rng(0)
    truth = make_t(matrix_from_rpy(0.05, -0.04, 0.7), [1.0, -0.5, 0.2])
    for a in (2, 10, 30):
        s = np.r_[np.full(3, 0.3), np.full(3, math.radians(a))]
        err = {1: [], 5: []}
        for _ in range(20):
            p, n, d = lidar_planes(truth, 300, rng, 0.02)
            T0 = truth @ exp_se3(rng.normal(0, s))
            for k in err:
                T, _, _ = iterated_ekf(T0, np.diag(s ** 2), p, n, d, 0.02, iters=k)
                e = log_se3(inv_se3(truth) @ T)
                err[k].append((np.linalg.norm(e[:3]), np.linalg.norm(e[3:])))
        r = {k: np.sqrt(np.mean(np.square(v), axis=0)) for k, v in err.items()}
        print(f"  prior 0.3 m, {a:2d} deg per axis: EKF {r[1][0] * 1e3:6.1f} mm {deg(r[1][1]):.3f} deg | 5 iterations {r[5][0] * 1e3:4.1f} mm {deg(r[5][1]):.3f} deg")
    P = np.diag([0.09] * 3 + [0.01] * 3 + [0.01] * 12)                                 # 18 states, 6 observed
    for m in (300, 1200, 3000):
        p, n, d = lidar_planes(truth, m, rng, 0.02)
        H = np.zeros((m, 18))
        H[:, :6] = np.hstack([n @ truth[:3, :3], np.cross(p, n @ truth[:3, :3])])
        t = [time.perf_counter()]
        K1 = np.linalg.solve(H @ P @ H.T + 4e-4 * np.eye(m), H @ P).T
        t.append(time.perf_counter())
        K2 = np.linalg.solve(H.T @ H / 4e-4 + np.linalg.inv(P), H.T / 4e-4)
        t.append(time.perf_counter())
        print(f"  {m:4d} points: gain through {m}x{m} {1e3 * (t[1] - t[0]):7.1f} ms, through 18x18 {1e3 * (t[2] - t[1]):5.2f} ms, "
              f"largest difference {np.abs(K1 - K2).max():.0e}")


def show_imu():
    print("14.7 IMU between two scans")
    for tilt, t in ((1.0, 0.1), (1.0, 1.0), (1.0, 10.0), (0.1, 1.0)):
        print(f"  tilt error {tilt} deg, {t:4.1f} s: horizontal error {0.5 * G * math.sin(math.radians(tilt)) * t ** 2 * 1e3:8.1f} mm")
    x = (np.eye(3), np.zeros(3), np.zeros(3), np.zeros(3), np.zeros(3), np.array([0, 0, -G]))
    P = np.diag(np.repeat(np.square([math.radians(0.5), 0.01, 0.02, math.radians(0.05), 0.05, 0.01]), 3))
    Q = np.zeros((18, 18))
    Q[0:3, 0:3], Q[6:9, 6:9] = np.eye(3) * (0.003 * 0.005) ** 2, np.eye(3) * (0.05 * 0.005) ** 2
    for k in range(1, 201):                          # 1 s at 200 Hz
        x, F = imu_step(x, np.zeros(3), np.array([0, 0, G]), 0.005)
        P = F @ P @ F.T + Q
        if k in (20, 200):
            print(f"  standing still, {k * 0.005:.1f} s at 200 Hz: sigma x {1e3 * math.sqrt(P[3, 3]):.1f} mm, vx {1e3 * math.sqrt(P[6, 6]):.0f} mm/s")
    print("14.7 corridor: walls, floor and ceiling only, prior 5 cm off on every axis, sigma 5 cm, 2 deg")
    rng = np.random.default_rng(0)
    truth = np.eye(4)
    p, n, d = lidar_planes(truth, 1200, rng, 0.02)
    side = np.abs(n[:, 0]) < 0.5                     # drop the two end walls
    T0 = truth @ exp_se3(np.array([0.05, 0.05, 0.05, 0, 0, 0]))
    P0 = np.diag([0.05**2] * 3 + [math.radians(2) ** 2] * 3)
    for name, use in (("hall with end walls", np.ones(len(n), bool)), ("corridor", side)):
        T, P1, _ = iterated_ekf(T0, P0, p[use], n[use], d[use], 0.02)
        H = np.hstack([n[use], np.cross(p[use], n[use])])
        lam = np.linalg.eigvalsh(H.T @ H / use.sum())
        print(f"  {name:20s}: error {(1e3 * T[:3, 3]).round(1)} mm, sigma {(1e3 * np.sqrt(np.diag(P1)[:3])).round(1)} mm, "
              f"smallest eigenvalue of H'H/m {lam[0]:.1e}")


SECTIONS = dict(grid=show_grid, rbpf=show_rbpf, graph=show_graph, sparse=show_sparse, marginal=show_marginal,
                loop=show_loop, agree=show_agree, context=show_context, slam=show_slam, lio=show_lio, imu=show_imu)


def main(argv):
    folder = argv[argv.index("--pgm") + 1] if "--pgm" in argv else None
    names = [a for a in argv if a in SECTIONS] or list(SECTIONS)
    for name in names:
        SECTIONS[name](folder) if name == "slam" else SECTIONS[name]()


if __name__ == "__main__":
    main(sys.argv[1:])
