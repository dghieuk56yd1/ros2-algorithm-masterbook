#!/usr/bin/env python3
"""Lessons 8.6, 9.5, 15.4, 18.1, 18.2, 22.1, 22.2, 23.1: intermediate algorithms. Relay tuning, LiDAR features, PRM, Smith predictor, disturbance
observer, frontier exploration, coverage, multi-object tracking.

Run from the repo root to print every number used in the chapter:
    python3 docs/scripts/intermediate_algorithms.py
    python3 docs/scripts/intermediate_algorithms.py smith cover   # one section: relay lines prm smith eso frontier cover track
Units are SI (m, rad, s). Grids are indexed [row, column]. Requires numpy.
"""
import heapq
import math
import sys
from collections import deque
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from basic_algorithms import STEPS4, descend, rooms, wavefront  # noqa: E402
from planning_control import World, rrt_connect  # noqa: E402

GAIN, TAU, DEAD = 15.385, 0.08, 0.04                            # wheel motor of chapter 8, with 40 ms of delay


# --8<-- [start:relay]
class Lag:
    """K / (tau s + 1) with a dead time and an input disturbance, integrated exactly over each step."""

    def __init__(self, gain=GAIN, tau=TAU, dead=DEAD, dt=0.001):
        self.gain, self.keep, self.y = gain, math.exp(-dt / tau), 0.0
        self.pipe = deque([0.0] * int(round(dead / dt)))

    def step(self, u, load=0.0):
        self.pipe.append(u)
        u = self.pipe.popleft()
        self.y = self.keep * self.y + (1 - self.keep) * self.gain * (u + load)
        return self.y


def relay_test(plant, d=0.2, dt=0.001, seconds=3.0):
    """Drive the plant with +-d by the sign of the error. Returns (amplitude, period) of the steady oscillation."""
    u, y, last, flips, peaks, peak = d, 0.0, 0.0, [], [], 0.0
    for n in range(int(seconds / dt)):
        y = plant.step(u)
        u = -d if y > 0 else d
        peak = max(peak, abs(y))
        if y > 0 >= last:                                       # upward zero crossing
            flips.append(n * dt)
            peaks.append(peak)
            peak = 0.0
        last = y
    return float(np.mean(peaks[-5:])), float(np.mean(np.diff(flips[-6:])))


def ultimate(amplitude, period, d=0.2):
    """Describing function of the relay: its gain for the first harmonic is 4 d / (pi a)."""
    return 4 * d / (math.pi * amplitude), period


def pi_gains(ku, tu, rule):
    kp, ti = {"Ziegler-Nichols": (0.45 * ku, tu / 1.2), "Tyreus-Luyben": (ku / 3.2, 2.2 * tu)}[rule]
    return kp, kp / ti
# --8<-- [end:relay]


def ultimate_exact(gain=GAIN, tau=TAU, dead=DEAD):
    """Phase -180 deg: w dead + atan(w tau) = pi. Returns (Ku, Tu)."""
    lo, hi = 1e-6, math.pi / dead
    for _ in range(80):
        w = (lo + hi) / 2
        lo, hi = (w, hi) if w * dead + math.atan(w * tau) < math.pi else (lo, w)
    return math.hypot(1, w * tau) / gain, 2 * math.pi / w


def simc(gain=GAIN, tau=TAU, dead=DEAD):
    """Skogestad's rule with closed-loop time constant = dead time."""
    kp = tau / (gain * 2 * dead)
    return kp, kp / min(tau, 8 * dead)


def run_pi(kp, ki, plant, target=4.0, seconds=1.5, dt=0.001, period=0.02, load_at=None, load=-0.1, limit=1.0):
    integral, u, out = 0.0, 0.0, []
    for n in range(int(seconds / dt)):
        if n % int(period / dt) == 0:
            e = target - plant.y
            free = kp * e + integral
            u = max(-limit, min(limit, free))
            if u == free or free * e < 0:
                integral += ki * e * period
        out.append(plant.step(u, load if load_at is not None and n * dt >= load_at else 0.0))
    return np.array(out)


def step_quality(y, target, dt=0.001, band=0.05):
    outside = np.flatnonzero(np.abs(y - target) > band * target)
    return max(0.0, y.max() / target - 1), (outside[-1] + 1) * dt if len(outside) else 0.0


def show_relay():
    a, tu = relay_test(Lag())
    ku, _ = ultimate(a, tu)
    print("8.6 relay test on 15.385 / (0.08 s + 1) with 40 ms dead time, relay +-0.2")
    print(f"  oscillation {a:.3f} rad/s, period {tu:.4f} s; exact {GAIN * 0.2 * (1 - math.exp(-DEAD / TAU)):.3f} rad/s and "
          f"{2 * TAU * math.log(2 * math.exp(DEAD / TAU) - 1):.4f} s")
    kx, tx = ultimate_exact()
    print(f"  Ku {ku:.4f} (exact {kx:.4f}, {100 * (ku / kx - 1):+.0f} %), Tu {tu:.4f} (exact {tx:.4f}, {100 * (tu / tx - 1):+.0f} %)")
    rules = {r: pi_gains(ku, tu, r) for r in ("Ziegler-Nichols", "Tyreus-Luyben")}
    rules["SIMC (needs the model)"] = simc()
    for name, (kp, ki) in rules.items():
        over, settle = step_quality(run_pi(kp, ki, Lag(), limit=9), 4.0)
        over2, settle2 = step_quality(run_pi(kp, ki, Lag(gain=1.3 * GAIN), limit=9), 4.0)
        print(f"  {name:23s}: Kp {kp:.4f}, Ki {ki:.3f}: overshoot {100 * over:3.0f} %, settles in {settle:.2f} s; "
              f"motor 30 % stronger: {100 * over2:3.0f} %, {settle2:.2f} s")


# --8<-- [start:eso]
class Eso:
    """Extended state observer for y' = -a y + b0 u + f. f is everything the model does not know."""

    def __init__(self, a, b0, bandwidth, dt):
        A = np.array([[-a, 1.0], [0.0, 0.0]])
        self.F = np.eye(2) + A * dt + A @ A * dt * dt / 2
        self.G = np.array([dt - a * dt * dt / 2, 0.0]) * b0
        p = math.exp(-bandwidth * dt)                           # both observer poles at p
        a11, a12 = self.F[0]
        self.L = np.array([1 - p * p / a11, (1 - p) ** 2 / a12])
        self.x = np.zeros(2)                                    # estimates of (y, f)

    def update(self, y, u):
        """Predict with the command applied since the last call, then correct with the new measurement."""
        ahead = self.F @ self.x + self.G * u
        self.x = ahead + self.L * (y - ahead[0])
        return self.x


def adrc_command(eso, target, a, b0, bandwidth):
    """Cancel the estimated disturbance, then ask for a first-order response of the given bandwidth."""
    y, f = eso.x
    return (bandwidth * (target - y) + a * y - f) / b0
# --8<-- [end:eso]


def run_eso(observer=60.0, control=12.0, plant=None, target=4.0, seconds=2.0, load_at=1.0, load=-0.1, sigma=0.0, seed=0,
            use_f=True, dt=0.001, period=0.02):
    plant, rng = plant or Lag(dead=0.0), np.random.default_rng(seed)
    a, b0 = 1 / TAU, GAIN / TAU
    eso, u, rows = Eso(a, b0, observer, period), 0.0, []
    for n in range(int(seconds / dt)):
        if n % int(period / dt) == 0:
            eso.update(plant.y + rng.normal(0, sigma) if sigma else plant.y, u)
            if not use_f:
                eso.x[1] = 0.0
            u = max(-1.0, min(1.0, adrc_command(eso, target, a, b0, control)))
        plant.step(u, load if n * dt >= load_at else 0.0)
        rows.append((plant.y, u, eso.x[1]))
    return np.array(rows)


def show_eso():
    print("22.2 disturbance observer: wheel motor without dead time, a load worth 0.1 duty comes on at t = 1 s")
    print(f"  the load as f: b0 * (-0.1) = {-0.1 * GAIN / TAU:.2f} rad/s^2")
    for name, kw in (("no disturbance estimate", dict(use_f=False)), ("observer 30 rad/s", dict(observer=30.0)),
                     ("observer 60 rad/s", dict(observer=60.0)), ("observer 120 rad/s", dict(observer=120.0))):
        r = run_eso(**kw)
        noisy = run_eso(sigma=0.1, load=0.0, **kw)
        drop = 4 - r[1000:, 0].min()
        out = np.flatnonzero(np.abs(r[1000:, 0] - 4) > 0.08)
        back = f"{(out[-1] + 1) / 1000:.2f} s" if len(out) and out[-1] < 990 else "never"
        print(f"  {name:24s}: dip {drop:.2f} rad/s, back inside 2 % after {back}, error at the end {4 - r[-1, 0]:+.3f}, "
              f"f at the end {r[-1, 2]:+.1f}, duty noise {noisy[1000:, 1].std():.4f}")
    weak = run_eso(plant=Lag(gain=0.7 * GAIN, dead=0.0), load=0.0)
    print(f"  motor 30 % weaker, no load: error at the end {4 - weak[-1, 0]:+.3f} rad/s, f = {weak[-1, 2]:+.1f}")
    for dead in (0.02, 0.04, 0.06):
        swing = [np.ptp(run_eso(plant=Lag(dead=dead), observer=wo, load=0.0, seconds=4)[-500:, 0]) for wo in (30.0, 60.0, 120.0)]
        print(f"  {1e3 * dead:.0f} ms of dead time the model ignores: swing after 3.5 s with observer 30, 60, 120 rad/s: "
              + ", ".join(f"{x:.2f}" for x in swing) + " rad/s")


# --8<-- [start:smith]
class SmithPi:
    """PI on the output of a delay-free model, corrected by what the delayed model failed to predict."""

    def __init__(self, kp, ki, gain, tau, dead, period):
        self.kp, self.ki, self.period, self.integral = kp, ki, period, 0.0
        self.keep, self.gain, self.fast = math.exp(-period / tau), gain, 0.0
        self.pipe = deque([0.0] * int(round(dead / period)))   # past outputs of the delay-free model

    def command(self, target, y):
        slow = self.pipe[0] if self.pipe else self.fast        # the model as the sensor would see it
        e = target - (self.fast + (y - slow))
        free = self.kp * e + self.integral
        u = max(-1.0, min(1.0, free))
        if u == free or free * e < 0:
            self.integral += self.ki * e * self.period
        self.pipe.append(self.fast)
        if self.pipe:
            self.pipe.popleft()
        self.fast = self.keep * self.fast + (1 - self.keep) * self.gain * u
        return u
# --8<-- [end:smith]


def run_smith(kp, ki, dead_true, dead_model=0.2, target=4.0, seconds=3.0, period=0.02, dt=0.001, load_at=None):
    plant = Lag(dead=dead_true)
    ctrl, u, out = SmithPi(kp, ki, GAIN, TAU, dead_model, period), 0.0, []
    for n in range(int(seconds / dt)):
        if n % int(period / dt) == 0:
            u = ctrl.command(target, plant.y)
        out.append(plant.step(u, -0.1 if load_at is not None and n * dt >= load_at else 0.0))
    return np.array(out)


def show_smith():
    kp, ki = 0.065, 0.065 / 0.08                                # delay-free loop: time constant tau / (K kp) = 0.08 s
    slow = simc(dead=0.2)
    print("22.1 Smith predictor: the wheel motor seen through 200 ms of network delay")
    ku, _ = ultimate_exact(dead=0.2)
    print(f"  Ku with the delay is {ku:.4f}; the fast PI has Kp {kp} (closed-loop time constant {TAU / (GAIN * kp):.3f} s)")
    for name, y in (("fast PI, no delay", run_pi(kp, ki, Lag(dead=0.0), seconds=3)),
                    ("fast PI, delay", run_pi(kp, ki, Lag(dead=0.2), seconds=3)),
                    ("slow PI (SIMC), delay", run_pi(*slow, Lag(dead=0.2), seconds=3)),
                    ("Smith, exact model", run_smith(kp, ki, 0.2)),
                    ("Smith, delay 10 % longer", run_smith(kp, ki, 0.22)),
                    ("Smith, delay 20 % longer", run_smith(kp, ki, 0.24)),
                    ("Smith, delay 40 % longer", run_smith(kp, ki, 0.28)),
                    ("Smith, delay 40 % shorter", run_smith(kp, ki, 0.12))):
        over, settle = step_quality(y, 4.0)
        done = f"settles in {settle:.2f} s" if settle < 2.9 else "does not settle in 3 s"
        print(f"  {name:26s}: overshoot {100 * over:4.0f} %, {done}")


# --8<-- [start:lines]
def dbscan(points, eps, min_pts):
    """Cluster label of every point; -1 is noise."""
    near = np.linalg.norm(points[:, None] - points[None], axis=2) <= eps
    core = near.sum(axis=1) >= min_pts                          # the point counts itself
    label, k = np.full(len(points), -1), 0
    for s in np.flatnonzero(core):
        if label[s] >= 0:
            continue
        label[s], stack = k, [s]
        while stack:                                            # grow through core points only
            p = stack.pop()
            for q in np.flatnonzero(near[p] & (label < 0)):
                label[q] = k
                if core[q]:
                    stack.append(q)
        k += 1
    return label


def fit_line(p):
    """Total least squares: n . x = rho with |n| = 1. Returns (n, rho, rms distance)."""
    c = p.mean(axis=0)
    w, V = np.linalg.eigh((p - c).T @ (p - c) / len(p))
    n = V[:, 0]                                                 # direction of least spread is the normal
    return n, float(n @ c), math.sqrt(max(w[0], 0.0))


def split(p, tol, first=0):
    """Indices (a, b) of straight pieces of an ordered point list: cut at the farthest point from the chord."""
    if len(p) < 3:
        return [(first, first + len(p) - 1)]
    d = p[-1] - p[0]
    off = np.abs(d[0] * (p[:, 1] - p[0, 1]) - d[1] * (p[:, 0] - p[0, 0])) / max(np.linalg.norm(d), 1e-9)
    k = int(off.argmax())
    if off[k] <= tol or k in (0, len(p) - 1):
        return [(first, first + len(p) - 1)]
    return split(p[:k + 1], tol, first) + split(p[k:], tol, first + k)


def split_and_merge(p, tol=0.05, min_points=6):
    """Line pieces of one ordered cluster. Neighbours that fit one line within tol are joined again."""
    pieces = split(p, tol)
    i = 0
    while i < len(pieces) - 1:
        a, b = pieces[i][0], pieces[i + 1][1]
        n, rho, _ = fit_line(p[a:b + 1])
        if np.abs(p[a:b + 1] @ n - rho).max() <= tol:
            pieces[i:i + 2] = [(a, b)]
            i = max(i - 1, 0)
        else:
            i += 1
    return [(a, b) for a, b in pieces if b - a + 1 >= min_points]


def corner(l1, l2):
    """Intersection of two lines (n, rho)."""
    return np.linalg.solve(np.array([l1[0], l2[0]]), [l1[1], l2[1]])


def fit_circle(p):
    """Kasa fit: x^2 + y^2 = 2 a x + 2 b y + c is linear in (a, b, c). Returns (centre, radius)."""
    s = np.linalg.lstsq(np.column_stack([2 * p, np.ones(len(p))]), (p ** 2).sum(axis=1), rcond=None)[0]
    return s[:2], math.sqrt(s[2] + s[0] ** 2 + s[1] ** 2)
# --8<-- [end:lines]


ROOM = np.array([[-2.0, -1.5], [3.0, -1.5], [3.0, 1.0], [1.5, 1.0], [1.5, 2.0], [-2.0, 2.0]])      # L-shaped room, robot at 0
POST = np.array([1.2, -0.6]), 0.15


def room_scan(seed=0, n=360, sigma=0.01):
    """Scan of ROOM with one round post. Returns ordered points and the range."""
    rng = np.random.default_rng(seed)
    a = np.linspace(-math.pi, math.pi, n, endpoint=False)
    d = np.stack([np.cos(a), np.sin(a)], axis=1)
    r = np.full(n, np.inf)
    for p, q in zip(ROOM, np.roll(ROOM, -1, axis=0)):
        e = q - p
        den = d[:, 0] * e[1] - d[:, 1] * e[0]
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (p[0] * e[1] - p[1] * e[0]) / den
            s = (p[0] * d[:, 1] - p[1] * d[:, 0]) / den
        ok = (t > 0) & (s >= 0) & (s <= 1)
        r[ok] = np.minimum(r[ok], t[ok])
    c, rad = POST
    along, off2 = d @ c, c @ c - (d @ c) ** 2
    hit = (along > 0) & (off2 < rad ** 2)
    r[hit] = np.minimum(r[hit], along[hit] - np.sqrt(rad ** 2 - off2[hit]))
    r = r + rng.normal(0, sigma, n)
    return d * r[:, None], r


def scan_features(seed=0, eps=0.25, tol=0.04):
    """Clusters, lines [(n, rho, rms, first point, last point)] and circles of one scan."""
    p, r = room_scan(seed)
    label = dbscan(p, eps, 4)
    lines, circles = [], []
    for k in range(label.max() + 1):
        idx = np.flatnonzero(label == k)
        gap = np.flatnonzero(np.diff(idx) > 5)                  # a cluster may wrap around +-pi: start after the gap
        if len(gap):
            idx = np.roll(idx, -(gap[0] + 1))
        q = p[idx]
        extent = np.linalg.norm(q.max(axis=0) - q.min(axis=0))
        if extent < 0.6 and len(q) >= 5:
            circles.append(fit_circle(q))
            continue
        for a, b in split_and_merge(q, tol):
            m = min(2, (b - a) // 4)                            # the end points may belong to the next wall
            lines.append((*fit_line(q[a + m:b + 1 - m]), q[a], q[b]))
    return p, label, lines, circles


def corner_errors(seeds=50):
    """Per scan and corner: error of the intersected lines, distance to the nearest raw point."""
    out, single = [], []
    for seed in range(seeds):
        p, _, lines, _ = scan_features(seed)
        for v in ROOM:
            best = [np.linalg.norm(corner(l1, l2) - v) for i, l1 in enumerate(lines) for l2 in lines[:i]
                    if abs(l1[0] @ l2[0]) < 0.5 and np.linalg.norm(corner(l1, l2) - v) < 0.3]
            out.append(min(best, default=math.nan))
            single.append(np.linalg.norm(p - v, axis=1).min())
    return np.array(out).reshape(-1, len(ROOM)), np.array(single).reshape(-1, len(ROOM))


def show_lines():
    p, label, lines, circles = scan_features()
    print(f"9.5 one scan of 360 points, noise 10 mm: {label.max() + 1} clusters, {int((label < 0).sum())} noise points, "
          f"{len(lines)} lines, {len(circles)} circle")
    for n, rho, rms, a, b in lines:
        n, rho = (n, rho) if rho >= 0 else (-n, -rho)
        print(f"  line: normal {math.degrees(math.atan2(n[1], n[0])):7.2f} deg, distance {rho:.4f} m, rms {1e3 * rms:.1f} mm")
    print(f"  post: centre ({circles[0][0][0]:.3f}, {circles[0][0][1]:.3f}), radius {circles[0][1]:.3f} (true 1.2, -0.6, 0.15)")
    err, single = corner_errors()
    print(f"  corners over 50 scans: found {np.isfinite(err).sum()} of {err.size}, rms error {1e3 * np.sqrt(np.nanmean(err ** 2)):.1f} mm")
    for k, v in enumerate(ROOM):
        print(f"    corner {v.tolist()}: rms {1e3 * np.sqrt(np.nanmean(err[:, k] ** 2)):4.1f} mm, nearest raw point {1e3 * single[:, k].mean():5.1f} mm away")
    line = np.array([[0, 0], [1, 0.1], [2, 0.0], [3, 0.9], [4, 2.0]])
    d = line[-1] - line[0]
    off = np.abs(d[0] * line[:, 1] - d[1] * line[:, 0]) / np.linalg.norm(d)
    print(f"  hand example, distances to the chord: {np.round(off, 3).tolist()}")


# --8<-- [start:hungarian]
def hungarian(cost):
    """Cheapest assignment of n rows to m >= n columns, O(n^2 m). Returns the column of every row."""
    n, m = cost.shape
    u, v = np.zeros(n + 1), np.zeros(m + 1)                     # prices of rows and columns
    owner = np.zeros(m + 1, int)                                # row (from 1) that holds each column; column 0 is virtual
    for i in range(1, n + 1):
        owner[0], j0 = i, 0
        slack, back, used = np.full(m + 1, np.inf), np.zeros(m + 1, int), np.zeros(m + 1, bool)
        while True:                                             # Dijkstra over reduced costs
            used[j0] = True
            reduced = cost[owner[j0] - 1] - u[owner[j0]] - v[1:]
            better = ~used[1:] & (reduced < slack[1:])
            slack[1:][better], back[1:][better] = reduced[better], j0
            j1 = 1 + int(np.where(used[1:], np.inf, slack[1:]).argmin())
            delta = slack[j1]
            u[owner[used]] += delta
            v[used] -= delta
            slack[~used] -= delta
            j0 = j1
            if owner[j0] == 0:                                  # a free column: the path ends here
                break
        while j0:                                               # swap the owners along the path
            owner[j0] = owner[back[j0]]
            j0 = back[j0]
    out = np.empty(n, int)
    out[owner[1:][owner[1:] > 0] - 1] = np.flatnonzero(owner[1:] > 0)
    return out
# --8<-- [end:hungarian]


# --8<-- [start:track]
class Track:
    """Constant-velocity Kalman filter of one object, state (x, y, vx, vy)."""

    def __init__(self, ident, z, r=0.05, q=1.0):
        self.id, self.x, self.hits, self.missed = ident, np.array([*z, 0.0, 0.0]), 1, 0
        self.P, self.R, self.q = np.diag([r * r, r * r, 1.0, 1.0]), np.eye(2) * r * r, q

    def predict(self, dt):
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        G = np.array([[dt * dt / 2, 0], [0, dt * dt / 2], [dt, 0], [0, dt]])
        self.x, self.P = F @ self.x, F @ self.P @ F.T + self.q * G @ G.T

    def distance(self, z):
        """Mahalanobis distance squared and the log-determinant of the innovation covariance."""
        S = self.P[:2, :2] + self.R
        e = z - self.x[:2]
        return e @ np.linalg.solve(S, e), math.log(np.linalg.det(S))

    def update(self, z):
        K = self.P[:, :2] @ np.linalg.inv(self.P[:2, :2] + self.R)
        self.x = self.x + K @ (z - self.x[:2])
        self.P = self.P - K @ self.P[:2]
        self.hits, self.missed = self.hits + 1, 0


class Tracker:
    """Predict, gate, assign, update, then start and drop tracks."""

    def __init__(self, gate=13.82, confirm=3, drop=8, greedy=False):
        self.tracks, self.next, self.gate, self.confirm, self.drop, self.greedy = [], 0, gate, confirm, drop, greedy

    def step(self, points, dt):
        for t in self.tracks:
            t.predict(dt)
        free, seen = set(range(len(points))), set()
        if self.tracks and len(points):
            n = len(self.tracks)
            cost = np.full((n, len(points) + n), 1e6)
            for i, t in enumerate(self.tracks):
                cost[i, len(points) + i] = self.gate + 5        # price of leaving this track without a point
                for j, z in enumerate(points):
                    d2, logdet = t.distance(z)
                    if d2 < self.gate:
                        cost[i, j] = d2 + logdet + 12           # +12 keeps the prices positive
            for i, j in self.match(cost, len(points)):
                self.tracks[i].update(points[j])
                free.discard(j)
                seen.add(i)
        for i, t in enumerate(self.tracks):
            t.missed += i not in seen
        self.tracks = [t for t in self.tracks if t.missed <= (self.drop if t.hits >= self.confirm else 1)]
        old = list(self.tracks)
        for j in sorted(free):
            if any(t.distance(points[j])[0] < 2 * self.gate for t in old):
                continue                                        # an outlier of a known object, not a new one
            self.tracks.append(Track(self.next, points[j]))
            self.next += 1
        return [t for t in self.tracks if t.hits >= self.confirm]

    def match(self, cost, m):
        if not self.greedy:
            return [(i, j) for i, j in enumerate(hungarian(cost)) if j < m and cost[i, j] < 1e6]
        out, c = [], cost[:, :m].copy()
        while c.size and c.min() < 1e6:                         # cheapest pair first
            i, j = np.unravel_index(c.argmin(), c.shape)
            out.append((i, j))
            c[i], c[:, j] = 1e6, 1e6
        return out
# --8<-- [end:track]


def people(rng, n=6, seconds=20.0, dt=0.1):
    """n people walking across a 6 x 6 m hall, turning smoothly near its sides. Returns positions (time, person, 2)."""
    p = rng.uniform(1.0, 5.0, (n, 2))
    a = rng.uniform(0, 2 * math.pi, n)
    speed = rng.uniform(0.6, 1.3, n)[:, None]
    v, out = speed * np.stack([np.cos(a), np.sin(a)], axis=1), []
    for _ in range(int(seconds / dt)):
        v = v + 2.0 * dt * (np.maximum(0, 1.2 - p) - np.maximum(0, p - 4.8))
        v = speed * v / np.linalg.norm(v, axis=1)[:, None]
        p = p + v * dt
        out.append(p.copy())
    return np.array(out)


def track_trial(greedy, seed, n=6, miss=0.1, clutter=0.5, sigma=0.05, dt=0.1):
    """Returns (identity switches, share of person-frames that are tracked, false track-frames per frame)."""
    rng = np.random.default_rng(seed)
    truth, tracker = people(rng, n, dt=dt), Tracker(greedy=greedy)
    owner, switches, covered, false = {}, 0, 0, 0
    for frame in truth:
        z = frame[rng.random(n) > miss]
        z = z + rng.normal(0, sigma, z.shape)
        z = np.vstack([z, rng.uniform(0, 6, (rng.poisson(clutter), 2))])
        tracks = tracker.step(z[rng.permutation(len(z))], dt)
        used = set()
        for k in range(n):
            near = [(np.linalg.norm(t.x[:2] - frame[k]), t.id) for t in tracks if t.id not in used]
            d, ident = min(near, default=(9, None))
            if d < 0.3:
                used.add(ident)
                covered += 1
                switches += owner.get(k, ident) != ident
                owner[k] = ident
        false += len(tracks) - len(used)
    return switches, covered / (n * len(truth)), false / len(truth)


def show_track(seeds=20):
    print("23.1 tracking")
    c = np.array([[1.0, 2.0], [1.1, 9.0]])
    print(f"  hand example {c.tolist()}: greedy pays {1.0 + 9.0}, Hungarian {c[np.arange(2), hungarian(c)].sum():.1f}")
    for n in (4, 8, 12):
        for greedy in (True, False):
            r = np.array([track_trial(greedy, s, n) for s in range(seeds)])
            print(f"  {n:2d} people, {'greedy   ' if greedy else 'Hungarian'}: {r[:, 0].mean():5.1f} identity switches in 20 s, "
                  f"{100 * r[:, 1].mean():.1f} % tracked, {r[:, 2].mean():.2f} false tracks per frame")


# --8<-- [start:prm]
class Prm:
    """Probabilistic roadmap: sample once, then answer many queries with A*."""

    def __init__(self, world, n, seed=0, gamma=None):
        rng = np.random.default_rng(seed)
        self.world, self.checks, pts = world, 0, []
        while len(pts) < n:
            p = rng.random(2) * world.size
            if self.free(p, p):
                pts.append(p)
        self.x, self.edges = np.array(pts), [[] for _ in pts]
        area = world.size.prod()                                # PRM*: radius that shrinks but keeps the graph connected
        self.radius = (gamma or 1.1 * 2 * math.sqrt(1.5 * area / math.pi)) * math.sqrt(math.log(n) / n)
        for i in range(n):
            d = np.linalg.norm(self.x[i + 1:] - self.x[i], axis=1)
            for j in i + 1 + np.flatnonzero(d < self.radius):
                if self.free(self.x[i], self.x[j]):
                    self.edges[i].append((int(j), float(d[j - i - 1])))
                    self.edges[j].append((i, float(d[j - i - 1])))

    def free(self, a, b):
        self.checks += 1
        return self.world.free(a, b)

    def query(self, start, goal):
        """Join start and goal to the roadmap, then A*. Returns (path, length)."""
        ends = []
        for p in (start, goal):
            d = np.linalg.norm(self.x - p, axis=1)
            ends.append({int(k): float(d[k]) for k in np.flatnonzero(d < self.radius) if self.free(p, self.x[k])})
        if self.free(start, goal):
            return np.array([start, goal]), float(np.linalg.norm(goal - start))
        h = np.linalg.norm(self.x - goal, axis=1)
        g, parent = dict(ends[0]), {k: None for k in ends[0]}
        heap, best, last = [(c + h[k], k) for k, c in g.items()], math.inf, None
        heapq.heapify(heap)
        while heap and heap[0][0] < best:
            f, k = heapq.heappop(heap)
            if f > g[k] + h[k] + 1e-12:
                continue                                        # stale entry
            if k in ends[1] and g[k] + ends[1][k] < best:
                best, last = g[k] + ends[1][k], k
            for j, c in self.edges[k]:
                if g[k] + c < g.get(j, math.inf):
                    g[j], parent[j] = g[k] + c, k
                    heapq.heappush(heap, (g[j] + h[j], j))
        if last is None:
            return None, math.inf
        path = [goal]
        while last is not None:
            path.append(self.x[last])
            last = parent[last]
        return np.array([start] + path[::-1]), best
# --8<-- [end:prm]


def prm_world(door=0.6):
    """10 x 6 m: two walls with doors, and boxes."""
    return World((10, 6), [(3.2, 0, 3.4, 4), (3.2, 4 + door, 3.4, 6), (6.6, 0, 6.8, 1.2), (6.6, 1.2 + door, 6.8, 6),
                           (1.2, 1.5, 2.2, 2.5), (4.4, 2.5, 5.6, 3.5), (8, 3, 9, 4)])


class CountingWorld(World):
    checks = 0

    def free(self, a, b):
        self.checks += 1
        return super().free(a, b)


def free_points(world, n, seed):
    rng, out = np.random.default_rng(seed), []
    while len(out) < n:
        p = rng.random(2) * world.size
        if world.free(p, p):
            out.append(p)
    return np.array(out)


def show_prm():
    print("15.4 PRM on a 10 x 6 m map with two doors of 0.6 m; 50 random queries")
    w = prm_world()
    pts = free_points(w, 100, 1)
    pairs = list(zip(pts[:50], pts[50:]))
    dense = Prm(w, 2500, seed=9)
    best = np.array([dense.query(a, b)[1] for a, b in pairs])
    for n in (50, 100, 200, 400, 800):
        ok, ratio, build, ask = [], [], [], []
        for seed in range(5):
            m = Prm(w, n, seed)
            build.append(m.checks)
            length = np.array([m.query(a, b)[1] for a, b in pairs])
            ask.append((m.checks - build[-1]) / 50)
            good = np.isfinite(length)
            ok.append(good.mean())
            ratio.append((length[good] / best[good]).mean())
        print(f"  n = {n:3d}, radius {m.radius:.2f} m: {100 * np.mean(ok):5.1f} % solved, {100 * (np.mean(ratio) - 1):4.1f} % longer than "
              f"n = 2500; {np.mean(build):6.0f} segment tests to build, {np.mean(ask):.0f} per query")
    cw = CountingWorld((10, 6), w.boxes)
    lengths = []
    for k, (a, b) in enumerate(pairs):
        path, _ = rrt_connect(cw, a, b, seed=k)
        lengths.append(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
    print(f"  RRT-Connect, every query from zero: {cw.checks / 50:.0f} segment tests per query, "
          f"{100 * (np.mean(np.array(lengths) / best) - 1):.0f} % longer")
    for door in (0.6, 0.3, 0.1):
        w = prm_world(door)
        a, b = np.array([0.5, 0.5]), np.array([9.5, 5.5])
        rate = [100 * np.mean([np.isfinite(Prm(w, n, s).query(a, b)[1]) for s in range(20)]) for n in (100, 200, 400)]
        print(f"  doors of {door:.1f} m: solved with n = 100, 200, 400: {rate[0]:.0f} %, {rate[1]:.0f} %, {rate[2]:.0f} %")


# --8<-- [start:cover]
def cells_of(blocked, jump=2):
    """Boustrophedon decomposition. Sweep column by column; a cell ends where the free intervals split or join,
    or where an end of the interval moves by more than `jump` rows at once (a doorway, a square corner).

    Returns a list of cells, each a list of (column, first row, last row).
    """
    def intervals(i):
        col = np.concatenate([[True], blocked[:, i], [True]])
        edges = np.flatnonzero(np.diff(col.astype(int)))
        return [(int(a), int(b) - 1) for a, b in zip(edges[::2], edges[1::2])]

    cells, active = [], []                                      # active: (cell index, interval) of the last column
    for i in range(blocked.shape[1]):
        now, fresh = intervals(i), []
        touch = [[k for k, (_, (a, b)) in enumerate(active) if a <= d and c <= b] for c, d in now]
        uses = [sum(k in t for t in touch) for k in range(len(active))]
        for (c, d), t in zip(now, touch):
            one = len(t) == 1 and uses[t[0]] == 1
            if one and max(abs(c - active[t[0]][1][0]), abs(d - active[t[0]][1][1])) <= jump:
                index = active[t[0]][0]                         # one to one: the same cell goes on
            else:                                               # split, join or first sight: a new cell
                index = len(cells)
                cells.append([])
            cells[index].append((i, c, d))
            fresh.append((index, (c, d)))
        active = fresh
    return cells


def sweep(cell, width, flip_x=False, flip_y=False):
    """Way points (row, column) of a lawn-mower pattern with lanes `width` columns apart."""
    lanes = list(range(0, len(cell) - 1, width)) + [len(cell) - 1]
    if flip_x:
        lanes.reverse()
    out = []
    for k, lane in enumerate(lanes):
        i, a, b = cell[lane]
        ends = [(a, i), (b, i)]
        out += ends[::-1] if (k % 2 == 0) == flip_y else ends
    return out


def cover(blocked, start, width):
    """Visit every cell, nearest entry first, joined by shortest grid paths. Returns the path of the robot centre.

    `blocked` must already be swollen by half the tool, so the centre may drive right up to it.
    """
    todo = [c for c in cells_of(blocked) if c]
    path = [start]
    while todo:
        dist = wavefront(blocked, path[-1])
        options = [(dist[p[0]], k, p) for k, c in enumerate(todo) for fx in (False, True) for fy in (False, True)
                   for p in [sweep(c, width, fx, fy)] if dist[p[0]] >= 0]
        if not options:
            break                                               # the rest cannot be reached
        _, k, points = min(options)
        for p in points:
            path += descend(wavefront(blocked, p), path[-1])[1:]
        todo.pop(k)
    return path
# --8<-- [end:cover]


def painted(path, shape, width):
    """Times each cell was newly entered by a square tool `width` cells wide."""
    count, last = np.zeros(shape, int), np.zeros(shape, bool)
    h = width // 2
    for j, i in path:
        now = np.zeros(shape, bool)
        now[max(0, j - h):j + h + 1, max(0, i - h):i + h + 1] = True
        count += now & ~last
        last = now
    return count


def bounce(blocked, start, steps, rng):
    """Random robot vacuum: straight until it touches something, then a random new direction."""
    p, a, path = np.array(start, float), rng.uniform(0, 2 * math.pi), [start]
    while len(path) < steps:
        q = p + 0.5 * np.array([math.sin(a), math.cos(a)])
        cell = (int(round(q[0])), int(round(q[1])))
        if blocked[cell]:
            a = rng.uniform(0, 2 * math.pi)
            continue
        p = q
        if cell != path[-1]:
            path.append(cell)
    return path


def swell(blocked, h):
    """Grow the obstacles by h cells in both axes: where a square tool of half width h may not stand."""
    out = blocked.copy()
    for dj in range(-h, h + 1):
        for di in range(-h, h + 1):
            out |= np.roll(blocked, (dj, di), axis=(0, 1))
    return out


def travel(path):
    """Length in cells; diagonal steps of the bouncing robot count sqrt 2."""
    return sum(math.hypot(p[0] - q[0], p[1] - q[1]) for p, q in zip(path, path[1:]))


def show_cover():
    b, width, start = rooms(), 5, (5, 5)
    stand = swell(b, width // 2)
    reach = painted([tuple(c) for c in np.argwhere(wavefront(stand, start) >= 0)], b.shape, width) > 0
    cells = [c for c in cells_of(stand) if c]
    path = cover(stand, start, width)
    n = painted(path, b.shape, width)
    print(f"18.2 coverage of the three rooms (cells of 5 cm, tool 0.25 m): {len(cells)} cells of the decomposition")
    print(f"  floor a square tool can reach: {reach.sum()} of {(~b).sum()} free cells")
    length = travel(path)
    print(f"  boustrophedon: {0.05 * length:.1f} m, {100 * (n[reach] > 0).mean():.1f} % covered, "
          f"{100 * (n[reach] > 1).mean():.0f} % passed more than once; lower bound {0.05 * reach.sum() / width:.1f} m")
    for factor in (1, 2, 4, 8):
        c = []
        for seed in range(10):
            walk = bounce(stand, start, int(factor * length * 1.4), np.random.default_rng(seed))
            total = np.cumsum([0] + [math.hypot(p[0] - q[0], p[1] - q[1]) for p, q in zip(walk, walk[1:])])
            walk = walk[:int(np.searchsorted(total, factor * length)) + 1]
            c.append((painted(walk, b.shape, width)[reach] > 0).mean())
        print(f"  random bounce, {factor} x that length: {100 * np.mean(c):.1f} % covered on average, {100 * min(c):.1f} % at worst")
    small = np.zeros((5, 7), bool)
    small[2, 2:5] = True
    print(f"  hand example, 5 x 7 with a bar in the middle: cells {[(c[0][0], c[-1][0], c[0][1], c[0][2]) for c in cells_of(small)]}")


# --8<-- [start:frontier]
UNKNOWN, FREE, WALL = -1, 0, 1


def look(world, known, pose, reach):
    """Reveal what a 360 deg LiDAR sees from a cell."""
    for a in np.linspace(0, 2 * math.pi, 240, endpoint=False):
        dj, di = math.sin(a) / 2, math.cos(a) / 2               # half-cell steps
        for k in range(2 * reach):
            c = (int(round(pose[0] + k * dj)), int(round(pose[1] + k * di)))
            if world[c]:
                known[c] = WALL
                break
            known[c] = FREE


def frontiers(known):
    """Groups of free cells that touch the unknown (8-connected), largest first."""
    unknown = np.pad(known == UNKNOWN, 1)
    touch = unknown[:-2, 1:-1] | unknown[2:, 1:-1] | unknown[1:-1, :-2] | unknown[1:-1, 2:]
    left, groups = {tuple(c) for c in np.argwhere((known == FREE) & touch)}, []
    while left:
        group, stack = [], [left.pop()]
        while stack:
            j, i = stack.pop()
            group.append((j, i))
            for v in [(j + dj, i + di) for dj in (-1, 0, 1) for di in (-1, 0, 1)]:
                if v in left:
                    left.remove(v)
                    stack.append(v)
        groups.append(group)
    return sorted(groups, key=len, reverse=True)


def next_goal(known, pose, rule, min_size=3):
    """Cell to drive to, or None when the map is complete."""
    dist, best, choice = wavefront(known != FREE, pose), math.inf, None
    for group in frontiers(known):
        cells = [c for c in group if dist[c] >= 0]
        if len(group) < min_size or not cells:
            continue
        middle = np.mean(group, axis=0)
        cell = min(cells, key=lambda c: (c[0] - middle[0]) ** 2 + (c[1] - middle[1]) ** 2)
        score = {"nearest": dist[cell], "largest": -len(group), "gain": dist[cell] - 3.0 * len(group)}[rule]
        if score < best:
            best, choice = score, cell
    return choice


def explore(world, start, rule="nearest", reach=20, limit=400):
    """Returns (known map, cells driven, share of the reachable floor seen after each leg)."""
    known, pose, driven = np.full(world.shape, UNKNOWN), start, 0
    floor, log, path = wavefront(world, start) >= 0, [], [start]
    for _ in range(limit):
        look(world, known, pose, reach)
        log.append((driven, float((known[floor] == FREE).mean())))
        goal = next_goal(known, pose, rule)
        if goal is None or goal == pose:
            break
        leg = descend(wavefront(known != FREE, goal), pose)
        leg = leg[:min(len(leg), 11)]                           # look again after at most 10 cells
        path += leg[1:]
        driven, pose = driven + len(leg) - 1, leg[-1]
    return known, path, log
# --8<-- [end:frontier]


def office():
    """60 x 90 cells: a corridor with six rooms."""
    b = np.zeros((60, 90), bool)
    b[[0, -1]] = b[:, [0, -1]] = True
    b[[24, 34]] = True
    b[:25, [30, 60]] = b[34:, [30, 60]] = True
    for i in (14, 44, 74):
        b[24, i:i + 6] = b[34, i - 4:i + 2] = False
    b[10:14, 8:16] = b[45:52, 40:46] = True
    return b


def show_frontier():
    print("18.1 frontier exploration of a corridor with six rooms (cells of 5 cm, LiDAR range 1 m)")
    b = office()
    starts = [(29, 5), (29, 45), (5, 5), (50, 85), (12, 45), (50, 15)]
    for rule in ("nearest", "largest", "gain"):
        runs = [explore(b, s, rule) for s in starts]
        full = [0.05 * r[2][-1][0] for r in runs]
        ninety = [0.05 * next(d for d, share in r[2] if share >= 0.9) for r in runs]
        print(f"  {rule:8s}: {np.mean(full):.1f} m to finish (from {min(full):.1f} to {max(full):.1f}), {np.mean(ninety):.1f} m to 90 %, "
              f"floor seen {100 * np.mean([r[2][-1][1] for r in runs]):.1f} %")


SECTIONS = dict(relay=show_relay, lines=show_lines, prm=show_prm, smith=show_smith, eso=show_eso, frontier=show_frontier,
                cover=show_cover, track=show_track)

if __name__ == "__main__":
    for section in sys.argv[1:] or SECTIONS:
        SECTIONS[section]()
