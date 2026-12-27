#!/usr/bin/env python3
"""Lessons 8.1, 11.2, 11.3, 13.1, 16.1 to 16.4: first algorithms. Signal filters, BFS, Bug2, RLS, distance transform, potential field, VFH, Stanley.

Run from the repo root to print every number used in the chapter:
    python3 docs/scripts/basic_algorithms.py
    python3 docs/scripts/basic_algorithms.py filter bug     # one section: filter bfs bug rls edt apf vfh stanley
Units are SI (m, rad, s). Grids are indexed [row, column] = [y, x]. Requires numpy.
"""
import heapq
import math
import sys
from collections import deque

import numpy as np


# --8<-- [start:filter]
def moving_average(x, n):
    """Mean of the last n samples (fewer at the start)."""
    c = np.cumsum(np.concatenate([[0.0], x]))
    i = np.arange(1, len(x) + 1)
    j = np.maximum(i - n, 0)
    return (c[i] - c[j]) / (i - j)


def ema(x, alpha):
    """First-order low-pass: y += alpha (x - y)."""
    y, out = x[0], []
    for v in x:
        y += alpha * (v - y)
        out.append(y)
    return np.array(out)


def median(x, n):
    """Median of the last n samples (n odd)."""
    return np.array([np.median(x[max(0, i - n + 1):i + 1]) for i in range(len(x))])


def butterworth2(x, cutoff, rate):
    """Second-order Butterworth low-pass, bilinear transform with pre-warping. cutoff and rate in Hz."""
    k = math.tan(math.pi * cutoff / rate)
    a0 = 1 + math.sqrt(2) * k + k * k
    b0 = k * k / a0
    a1, a2 = 2 * (k * k - 1) / a0, (1 - math.sqrt(2) * k + k * k) / a0
    x1 = x2 = y1 = y2 = x[0]                                    # start settled on the first sample
    out = []
    for v in x:
        y = b0 * (v + 2 * x1 + x2) - a1 * y1 - a2 * y2
        x2, x1, y2, y1 = x1, v, y1, y
        out.append(y)
    return np.array(out)
# --8<-- [end:filter]


# --8<-- [start:rls]
class Rls:
    """Recursive least squares for y = phi . theta, with forgetting factor lam."""

    def __init__(self, n, lam=1.0, p0=1e3):
        self.theta, self.P, self.lam = np.zeros(n), np.eye(n) * p0, lam

    def update(self, phi, y):
        Pphi = self.P @ phi
        gain = Pphi / (self.lam + phi @ Pphi)
        self.theta = self.theta + gain * (y - phi @ self.theta)
        self.P = (self.P - np.outer(gain, Pphi)) / self.lam
        return self.theta
# --8<-- [end:rls]


# --8<-- [start:bfs]
STEPS4 = ((0, 1), (1, 0), (0, -1), (-1, 0))                    # right, up, left, down


def wavefront(blocked, goal):
    """Number of 4-connected steps from every free cell to the goal; -1 where the goal cannot be reached."""
    dist = np.full(blocked.shape, -1)
    dist[goal] = 0
    queue = deque([goal])
    while queue:
        j, i = queue.popleft()
        for dj, di in STEPS4:
            v = (j + dj, i + di)
            if 0 <= v[0] < blocked.shape[0] and 0 <= v[1] < blocked.shape[1] and not blocked[v] and dist[v] < 0:
                dist[v] = dist[j, i] + 1
                queue.append(v)
    return dist


def descend(dist, start):
    """Walk down the wave. Every step lowers dist by one, so the path is a shortest one."""
    if dist[start] < 0:
        return None
    path = [start]
    while dist[path[-1]] > 0:
        j, i = path[-1]
        path.append(next((j + dj, i + di) for dj, di in STEPS4
                         if 0 <= j + dj < dist.shape[0] and 0 <= i + di < dist.shape[1]
                         and dist[j + dj, i + di] == dist[j, i] - 1))
    return path
# --8<-- [end:bfs]


def dijkstra4(blocked, goal):
    """The same field with a heap, only to compare the amount of work. Returns (dist, heap operations)."""
    dist, heap, ops = {goal: 0}, [(0, goal)], 1
    while heap:
        d, (j, i) = heapq.heappop(heap)
        ops += 1
        if d > dist[j, i]:
            continue
        for dj, di in STEPS4:
            v = (j + dj, i + di)
            if 0 <= v[0] < blocked.shape[0] and 0 <= v[1] < blocked.shape[1] and not blocked[v] \
                    and d + 1 < dist.get(v, math.inf):
                dist[v] = d + 1
                heapq.heappush(heap, (d + 1, v))
                ops += 1
    return dist, ops


# --8<-- [start:edt]
def edt_1d(f):
    """min over p of (q - p)^2 + f[p], for every q: lower envelope of parabolas, O(n)."""
    n = len(f)
    v, z, k = [0] * n, [-math.inf] + [math.inf] * n, -1        # apexes, borders between them, last parabola
    for q in range(n):
        if f[q] == math.inf:
            continue                                            # no parabola here
        while k >= 0:
            p = v[k]
            s = ((f[q] + q * q) - (f[p] + p * p)) / (2 * (q - p))
            if s > z[k]:
                break
            k -= 1                                              # the new parabola hides the last one
        k += 1
        v[k], z[k], z[k + 1] = q, (s if k else -math.inf), math.inf
    if k < 0:
        return np.full(n, math.inf)
    out, k = np.empty(n), 0
    for q in range(n):
        while z[k + 1] < q:
            k += 1
        out[q] = (q - v[k]) ** 2 + f[v[k]]
    return out


def distance_transform(blocked):
    """Exact Euclidean distance [cells] from every cell centre to the nearest blocked cell centre."""
    f = np.where(blocked, 0.0, math.inf)
    f = np.array([edt_1d(col) for col in f.T]).T                # columns first
    return np.sqrt(np.array([edt_1d(row) for row in f]))        # then rows
# --8<-- [end:edt]


def distance_brute(blocked):
    obstacles = np.argwhere(blocked)
    j, i = np.indices(blocked.shape)
    d2 = (j[..., None] - obstacles[:, 0]) ** 2 + (i[..., None] - obstacles[:, 1]) ** 2
    return np.sqrt(d2.min(axis=-1))


# --8<-- [start:bug]
def m_line(start, goal):
    """4-connected cells along the straight segment start -> goal."""
    (j, i), dj, di = start, goal[0] - start[0], goal[1] - start[1]
    nj, ni = abs(dj), abs(di)
    cells, a, b = [start], 0, 0
    while a < nj or b < ni:
        if (2 * a + 1) * ni < (2 * b + 1) * nj:
            a, j = a + 1, j + (1 if dj > 0 else -1)
        else:
            b, i = b + 1, i + (1 if di > 0 else -1)
        cells.append((j, i))
    return cells


def bug2(blocked, start, goal, left_hand=True):
    """Bug2 on a grid. Returns (path, number of hit points, reached)."""
    line = m_line(start, goal)
    rank = {c: k for k, c in enumerate(line)}                   # progress along the m-line
    turn = 1 if left_hand else -1

    def free(c):
        return 0 <= c[0] < blocked.shape[0] and 0 <= c[1] < blocked.shape[1] and not blocked[c]

    path, hits = [start], 0
    while path[-1] != goal:
        here = path[-1]
        ahead = line[rank[here] + 1]
        if free(ahead):                                         # mode 1: follow the m-line
            path.append(ahead)
            continue
        hits += 1                                               # mode 2: follow the wall, hand on it
        hit = rank[here]
        heading = STEPS4.index((ahead[0] - here[0], ahead[1] - here[1]))
        heading = (heading - turn) % 4                          # turn away: the wall is now on the chosen hand
        first = None
        while True:
            j, i = path[-1]
            for side in (turn, 0, -turn, 2):                    # towards the wall, straight, away, back
                h = (heading + side) % 4
                v = (j + STEPS4[h][0], i + STEPS4[h][1])
                if free(v):
                    break
            else:
                return path, hits, False                        # walled in on all sides
            if first == (path[-1], h):
                return path, hits, False                        # same place, same move: went all the way round
            first = first or (path[-1], h)
            heading = h
            path.append(v)
            if v == goal:
                break
            if rank.get(v, -1) > hit:
                break                                           # on the m-line again, and closer to the goal
    return path, hits, True
# --8<-- [end:bug]


# --8<-- [start:apf]
def attract(q, goal, k=1.0, d_max=1.0):
    """Gradient descent direction of k |q - goal|^2 / 2, its size capped at k d_max."""
    e = goal - q
    d = np.linalg.norm(e)
    return k * e * min(1.0, d_max / max(d, 1e-9))


def repulse(q, posts, radius, eta=0.02, rho0=0.6):
    """Sum of eta (1/rho - 1/rho0) / rho^2, pointing away from each post closer than rho0."""
    d = q - posts
    r = np.linalg.norm(d, axis=1)
    rho = np.maximum(r - radius, 1e-3)
    size = np.where(rho < rho0, eta * (1 / rho - 1 / rho0) / rho ** 2, 0.0)
    return (size[:, None] * d / r[:, None]).sum(axis=0)


def apf_step(q, goal, posts, radius, v_max=0.3, dt=0.1, **field):
    f = attract(q, goal) + repulse(q, posts, radius, **field)
    return q + dt * f * min(1.0, v_max / max(np.linalg.norm(f), 1e-9))
# --8<-- [end:apf]


# --8<-- [start:vfh]
def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def vfh_direction(points, target, previous, robot=0.18, margin=0.05, reach=1.2, sectors=72, state=None,
                  low=0.15, high=0.35, wide=16, weights=(5.0, 2.0)):
    """VFH+ for a round robot. points: obstacles in the robot frame (n, 2); target, previous: directions [rad].

    Returns (direction or None, blocked sectors). Pass the blocked sectors back as `state` for the hysteresis.
    """
    size = 2 * math.pi / sectors
    centre = -math.pi + size * (np.arange(sectors) + 0.5)
    r, phi = np.hypot(points[:, 0], points[:, 1]), np.arctan2(points[:, 1], points[:, 0])
    near = r < reach
    r, phi = r[near], phi[near]
    density = np.zeros(sectors)
    grow = np.arcsin(np.minimum(1.0, (robot + margin) / np.maximum(r, 1e-6)))
    for ri, pi_, gi in zip(r, phi, grow):                       # each point fills the sectors that would hit it
        hit = np.abs(wrap(centre - pi_)) <= gi + size / 2
        density[hit] = np.maximum(density[hit], 1 - (ri - robot) / (reach - robot))
    blocked = density > high
    if state is not None:
        blocked |= state & (density > low)                      # between the thresholds: keep the last answer
    if blocked.all():
        return None, blocked
    if not blocked.any():
        return target, blocked
    candidates, first = [], int(np.flatnonzero(blocked)[0])
    order = (np.arange(sectors) + first) % sectors              # start at a blocked sector: no valley is cut in two
    run = []
    for s in list(order) + [first]:
        if not blocked[s]:
            run.append(s)
            continue
        if run:
            right, left = centre[run[0]], centre[run[0]] + size * (len(run) - 1)
            if len(run) < wide:                                 # narrow valley: through the middle
                candidates.append((right + left) / 2)
            else:                                               # wide: hug one border, or go straight at the target
                candidates += [right + size * wide / 2, left - size * wide / 2]
                if 0 <= (target - right) % (2 * math.pi) <= left - right:
                    candidates.append(target)
        run = []
    cost = [weights[0] * abs(wrap(c - target)) + weights[1] * abs(wrap(c - previous)) for c in candidates]
    return float(wrap(candidates[int(np.argmin(cost))])), blocked
# --8<-- [end:vfh]


# --8<-- [start:stanley]
def stanley(e, psi, v, k=1.0, k_soft=0.1, limit=0.6):
    """Steering angle. e: front axle to path, positive when the path is on the left; psi: path heading - car heading."""
    return max(-limit, min(limit, psi + math.atan2(k * e, k_soft + v)))


def nearest_on(path, p):
    """Index of the closest vertex, signed offset (positive: path on the left of its own direction of travel is < 0)."""
    k = int(np.argmin((path[:, 0] - p[0]) ** 2 + (path[:, 1] - p[1]) ** 2))
    dx, dy, h = path[k, 0] - p[0], path[k, 1] - p[1], path[k, 2]
    return k, -math.sin(h) * dx + math.cos(h) * dy
# --8<-- [end:stanley]


def pursuit(path, pose, lookahead, wheelbase, limit=0.6):
    """Pure pursuit steering for a car, rear axle reference."""
    k, _ = nearest_on(path, pose)
    while k < len(path) - 1 and math.hypot(path[k, 0] - pose[0], path[k, 1] - pose[1]) < lookahead:
        k += 1
    a = math.atan2(path[k, 1] - pose[1], path[k, 0] - pose[0]) - pose[2]
    d = max(1e-6, math.hypot(path[k, 0] - pose[0], path[k, 1] - pose[1]))
    return max(-limit, min(limit, math.atan2(2 * wheelbase * math.sin(a), d)))


# ---------------------------------------------------------------- numbers of the chapter


def noisy_speed(seed=0, rate=100):
    """Wheel speed: 0 then 5 rad/s from t = 1 s, white noise and 2 % spikes."""
    rng = np.random.default_rng(seed)
    t = np.arange(0, 5, 1 / rate)
    true = np.where(t >= 1, 5.0, 0.0)
    x = true + rng.normal(0, 0.3, len(t))
    spikes = rng.random(len(t)) < 0.02
    x[spikes] += rng.choice([-8.0, 8.0], spikes.sum())
    return t, true, x, spikes


def filter_table(seeds=40):
    """name -> (rms noise after settling without spikes, with spikes, delay to 50 % of the step [samples])."""
    bank = {"raw": lambda x: x, "moving average, n = 9": lambda x: moving_average(x, 9),
            "EMA, alpha = 0.2": lambda x: ema(x, 0.2), "median, n = 5": lambda x: median(x, 5),
            "Butterworth 2, 3.5 Hz": lambda x: butterworth2(x, 3.5, 100),
            "median 5 + EMA 0.33": lambda x: ema(median(x, 5), 1 / 3)}
    out = {}
    for name, f in bank.items():
        clean, dirty = [], []
        for seed in range(seeds):
            t, true, x, spikes = noisy_speed(seed)
            y = f(x)
            dirty.append(((y - true)[t > 2] ** 2).mean())
            rng = np.random.default_rng(1000 + seed)
            z = f(5 + rng.normal(0, 0.3, 500))
            clean.append(((z - 5)[100:] ** 2).mean())
        step = f(np.where(np.arange(200) >= 100, 1.0, 0.0))
        k = int(np.argmax(step >= 0.5))
        ramp = f(np.arange(400.0))                              # lag behind a ramp = group delay at low frequency
        out[name] = (math.sqrt(np.mean(clean)), math.sqrt(np.mean(dirty)), k - 100, 399 - ramp[-1])
    return out


def show_filter():
    print("8.1 filters on a 5 rad/s step, noise 0.3 rad/s, 2 % spikes of 8 rad/s, 100 Hz")
    for name, (clean, dirty, half, lag) in filter_table().items():
        print(f"  {name:24s}: rms {clean:.3f} without spikes, {dirty:.3f} with; half step after {half:2d} samples, "
              f"ramp lag {lag:.1f} samples")
    n = 9
    print(f"  equal noise and equal lag at alpha = 2 / (n + 1): n = {n}, alpha = {2 / (n + 1):.2f}, "
          f"sigma ratio {1 / math.sqrt(n):.3f}, lag {(n - 1) / 2:.0f} samples")
    x = np.array([5.0, 5.1, 13.0, 4.9, 5.0])
    print(f"  one spike {x.tolist()}: mean {x.mean():.2f}, median {np.median(x):.2f}")


def wheel_log(seed=0, n=600, change=300):
    """w[k+1] = a w[k] + b u[k] + c. At `change` a heavy load changes all three numbers."""
    rng = np.random.default_rng(seed)
    a = math.exp(-0.02 / 0.08)
    truth = [(a, 15.385 * (1 - a), -0.35 * 15.385 * (1 - a)), (0.85, 1.9, -0.9)]
    w, rows, u = 3.0, [], 0.6
    for k in range(n):
        if k % 15 == 0:
            u = rng.uniform(0.45, 1.0)
        th = truth[k >= change]
        new = th[0] * w + th[1] * u + th[2]
        rows.append((w, u, 1.0, new + rng.normal(0, 0.02)))
        w = new
    return np.array(rows), np.array(truth)


def show_rls():
    log, truth = wheel_log()
    print("13.1 RLS on w' = a w + b u + c, noise 0.02 rad/s; the load changes at sample 300")
    batch = np.linalg.lstsq(log[:300, :3], log[:300, 3], rcond=None)[0]
    first = Rls(3, p0=1e6)
    for row in log[:300]:
        first.update(row[:3], row[3])
    print(f"  true {np.round(truth[0], 4)}, batch {np.round(batch, 4)}, RLS {np.round(first.theta, 4)}, "
          f"largest difference {np.abs(batch - first.theta).max():.1e}")
    for lam in (1.0, 0.98, 0.9):
        est, trace = Rls(3, lam), []
        for row in log:
            trace.append(est.update(row[:3], row[3]).copy())
        trace = np.array(trace)
        err = np.abs(trace[:, 1] - truth[1, 1])
        after = np.flatnonzero(err[300:] > 0.1 * truth[1, 1])
        settle = f"{after[-1] + 1} samples" if after[-1] < 299 else "not within 300 samples"
        print(f"  lambda {lam:.2f}: b at the end {trace[-1, 1]:.3f} (true {truth[1, 1]}), inside 10 % after {settle}, "
              f"scatter of b in samples 200-300: {trace[200:300, 1].std():.3f}")
    est = Rls(1, 0.98, p0=1.0)
    for _ in range(300):
        est.update(np.zeros(1), 0.0)
    print(f"  no excitation for 300 samples, lambda 0.98: P grows {est.P[0, 0]:.0f} times (0.98^-300 = {0.98 ** -300:.0f})")
    est = Rls(1, 1.0, p0=100.0)
    for phi, y in ((1.0, 2.1), (2.0, 3.9), (3.0, 6.3)):
        est.update(np.array([phi]), y)
        print(f"  hand example, phi {phi:.0f}, y {y}: theta {est.theta[0]:.4f}, P {est.P[0, 0]:.4f}")


def rooms():
    """60 x 80 cells: three rooms, two doors, a pillar."""
    b = np.zeros((60, 80), bool)
    b[[0, -1]] = b[:, [0, -1]] = True
    b[:, 28] = b[:, 54] = True
    b[42:48, 28] = b[10:16, 54] = False
    b[24:34, 12:18] = True
    return b


def show_bfs():
    b = rooms()
    start, goal = (10, 8), (48, 70)
    dist = wavefront(b, goal)
    path = descend(dist, start)
    _, ops = dijkstra4(b, goal)
    free = int((dist >= 0).sum())
    print(f"11.2 wavefront on {b.shape}: {free} free cells, each entered once, path {len(path) - 1} steps")
    print(f"  Dijkstra gives the same field with {ops} heap operations")
    small = np.zeros((4, 5), bool)
    small[1, 1:4] = True
    print("  hand example, goal at the lower right:")
    for row in wavefront(small, (3, 4)):
        print("   ", " ".join("##" if v < 0 else f"{v:2d}" for v in row))


def show_edt():
    b = rooms()
    exact, brute = distance_transform(b), distance_brute(b)
    print(f"11.3 distance transform: largest difference from brute force {np.abs(exact - brute).max():.1e} cells")
    seeds = np.zeros((61, 61), bool)
    seeds[30, 30] = True
    exact = distance_transform(seeds)
    d8 = np.full(seeds.shape, math.inf)                         # 8-connected distance from one seed (octile)
    j, i = np.abs(np.indices(seeds.shape) - 30)
    d8 = np.maximum(i, j) + (math.sqrt(2) - 1) * np.minimum(i, j)
    err = (d8 - exact) / np.maximum(exact, 1)
    print(f"  a wave over 8 neighbours overestimates by up to {100 * err.max():.1f} %, over 4 neighbours by up to "
          f"{100 * ((i + j - exact) / np.maximum(exact, 1)).max():.1f} %")
    f = np.array([math.inf, 0, math.inf, math.inf, math.inf, 4.0, math.inf])
    print(f"  1D example f = {f.tolist()}: {edt_1d(f).tolist()}, border at {((4 + 25) - (0 + 1)) / (2 * 4)}")
    n, m = b.size, int(b.sum())
    print(f"  work: {2 * n} cells visited against {n * m} pairs in brute force")


def bug_world():
    b = np.zeros((40, 60), bool)
    b[8:30, 18:22] = True                                       # a wall across the m-line
    b[8:12, 18:30] = True
    b[16:36, 38:42] = True
    return b


def show_bug():
    b, start, goal = bug_world(), (20, 4), (22, 55)
    best = len(descend(wavefront(b, goal), start)) - 1
    print("16.1 Bug2")
    for left in (True, False):
        path, hits, ok = bug2(b, start, goal, left)
        print(f"  {'left' if left else 'right'} hand: reached {ok}, {len(path) - 1} steps, {hits} hit points; shortest {best}")
    closed = b.copy()
    closed[14:31, 50:59] = True
    closed[15:30, 51:58] = False
    path, hits, ok = bug2(closed, start, goal)
    print(f"  goal inside a closed room: reached {ok} after {len(path) - 1} steps")
    ratios = bug_ratios()
    print(f"  300 random maps with a path: reached {ratios[0]}, steps / shortest: median {np.median(ratios[1]):.2f}, "
          f"95 % {np.percentile(ratios[1], 95):.2f}, worst {max(ratios[1]):.2f}")


def bug_ratios(n=300, seed=0):
    rng, out, reached, tried = np.random.default_rng(seed), [], 0, 0
    while tried < n:
        b = np.zeros((40, 60), bool)
        for _ in range(12):
            j, i = rng.integers(2, 34), rng.integers(8, 48)
            b[j:j + rng.integers(2, 12), i:i + rng.integers(2, 8)] = True
        start, goal = (20, 2), (20, 57)
        d = wavefront(b, goal)
        if b[start] or d[start] < 0:
            continue
        tried += 1
        path, _, ok = bug2(b, start, goal)
        reached += ok
        if ok:
            out.append((len(path) - 1) / d[start])
    return reached, out


def post_field(rng, n=14, radius=0.12, robot=0.18):
    """Posts in a 6 x 4 m area with gaps wide enough for the robot; start and goal are clear."""
    start, goal, posts = np.array([0.3, 2.0]), np.array([5.7, 2.0]), []
    while len(posts) < n:
        p = rng.uniform((0.9, 0.2), (5.1, 3.8))
        if all(np.linalg.norm(p - q) > 2 * radius + 2 * robot + 0.24 for q in posts):
            posts.append(p)
    return start, goal, np.array(posts), radius


def drive_apf(start, goal, posts, radius, robot=0.18, seconds=90, **field):
    q, path = start.copy(), [start.copy()]
    for _ in range(int(seconds / 0.1)):
        q = apf_step(q, goal, posts, radius + robot, **field)
        path.append(q.copy())
        if np.linalg.norm(q - goal) < 0.1:
            return "arrived", np.array(path)
        if np.linalg.norm(q - posts, axis=1).min() < radius + robot:
            return "hit", np.array(path)
    return "stuck", np.array(path)


def post_scan(q, posts, radius, n=180, reach=2.0):
    """2D LiDAR: nearest return on round posts, in a frame with the axes of the map."""
    a = np.linspace(-math.pi, math.pi, n, endpoint=False)
    d = np.stack([np.cos(a), np.sin(a)], axis=1)
    rel = posts - q
    along = d @ rel.T
    off2 = (rel ** 2).sum(axis=1) - along ** 2
    hit = (off2 < radius ** 2) & (along > 0)
    r = np.where(hit, along - np.sqrt(np.maximum(radius ** 2 - off2, 0)), np.inf).min(axis=1)
    seen = r < reach
    return d[seen] * r[seen, None]


def drive_vfh(start, goal, posts, radius, robot=0.18, seconds=90, v=0.3, dt=0.1, turn=2.5, **kw):
    q, path, state = start.copy(), [start.copy()], None
    heading = math.atan2(*(goal - q)[::-1])
    for _ in range(int(seconds / dt)):
        target = math.atan2(*(goal - q)[::-1])
        pts = post_scan(q, posts, radius)
        direction, state = vfh_direction(pts, target, heading, robot, state=state,
                                         reach=min(1.2, np.linalg.norm(goal - q) + robot), **kw)
        if direction is None:
            return "stuck", np.array(path)
        error = wrap(direction - heading)
        heading = wrap(heading + max(-turn * dt, min(turn * dt, error)))
        q = q + v * dt * max(0.0, math.cos(error)) * np.array([math.cos(heading), math.sin(heading)])
        path.append(q.copy())
        if np.linalg.norm(q - goal) < 0.1:
            return "arrived", np.array(path)
        if np.linalg.norm(q - posts, axis=1).min() < radius + robot:
            return "hit", np.array(path)
    return "stuck", np.array(path)


def local_trials(n=100):
    out = {}
    for name, drive, kw in (("field, rho0 0.6", drive_apf, {}), ("field, rho0 0.3", drive_apf, dict(rho0=0.3)),
                            ("field, rho0 0.15", drive_apf, dict(rho0=0.15)), ("VFH+", drive_vfh, {})):
        ends, lengths = [], []
        for seed in range(n):
            end, path = drive(*post_field(np.random.default_rng(seed)), **kw)
            ends.append(end)
            if end == "arrived":
                lengths.append(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
        out[name] = {k: ends.count(k) for k in ("arrived", "stuck", "hit")}, float(np.median(lengths))
    return out


def balance_distance(eta=0.02, rho0=0.6, pull=1.0):
    """Clearance rho where the pull of the goal equals the push of one post straight ahead (bisection)."""
    lo, hi = 1e-3, rho0
    for _ in range(60):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if eta * (1 / mid - 1 / rho0) / mid ** 2 > pull else (lo, mid)
    return lo


def u_trap():
    """Posts that form a U opening towards the start."""
    x = np.concatenate([np.full(9, 3.0), np.linspace(2.0, 2.9, 5), np.linspace(2.0, 2.9, 5)])
    y = np.concatenate([np.linspace(1.2, 2.8, 9), np.full(5, 1.2), np.full(5, 2.8)])
    return np.array([0.3, 2.0]), np.array([5.7, 2.0]), np.column_stack([x, y]), 0.12


def show_apf():
    print("16.2 potential field")
    rho = balance_distance()
    print(f"  one post straight ahead: the forces cancel at a clearance of {rho:.3f} m")
    for name, scene in (("U trap", u_trap()),):
        end, path = drive_apf(*scene)
        print(f"  {name}: {end} at ({path[-1, 0]:.2f}, {path[-1, 1]:.2f})")
    print("  100 random post fields, every gap at least 0.24 m wider than the robot:")
    for name, (ends, length) in local_trials().items():
        print(f"    {name:17s}: {ends}, median length of the good runs {length:.2f} m")


def show_vfh():
    print("16.3 VFH+")
    end, path = drive_vfh(*u_trap())
    print(f"  U trap: {end} at ({path[-1, 0]:.2f}, {path[-1, 1]:.2f})")
    for d in (0.4, 0.8, 1.2):
        print(f"  a point {d} m away hides +-{math.degrees(math.asin(0.23 / d)):.1f} deg for robot 0.18 + margin 0.05")


def s_path(step=0.02):
    """Straight 2 m, left arc and right arc of radius 1 m over 90 deg, straight 3 m. Rows x, y, heading."""
    pose, out = np.array([0.0, 0.0, 0.0]), []
    for length, kappa in ((2.0, 0.0), (math.pi / 2, 1.0), (math.pi / 2, -1.0), (3.0, 0.0)):
        for _ in range(int(round(length / step))):
            out.append(pose.copy())
            h = pose[2] + kappa * step / 2
            pose = pose + step * np.array([math.cos(h), math.sin(h), kappa])
    return np.array(out)


def drive_car(kind, v=0.5, e0=0.3, delay=0.0, k=1.0, lookahead=0.5, wheelbase=0.3, dt=0.01, path=None):
    """Bicycle model. Returns rows (t, x, y, heading, offset of the front axle, steering)."""
    path = s_path() if path is None else path
    pose, log = np.array([0.0, -e0, 0.0]), []
    queue = deque([0.0] * int(round(delay / dt)))
    for n in range(int(25 / dt)):
        front = pose[:2] + wheelbase * np.array([math.cos(pose[2]), math.sin(pose[2])])
        i, e = nearest_on(path, front)
        if i >= len(path) - 2:
            break
        cmd = stanley(e, wrap(path[i, 2] - pose[2]), v, k) if kind == "stanley" else \
            pursuit(path, pose, lookahead, wheelbase)
        queue.append(cmd)
        steer = queue.popleft()
        _, rear = nearest_on(path, pose)
        log.append((n * dt, *pose, e, steer, rear))
        pose = pose + dt * v * np.array([math.cos(pose[2]), math.sin(pose[2]), math.tan(steer) / wheelbase])
    return np.array(log)


def show_stanley():
    print("16.4 Stanley against pure pursuit: bicycle, wheelbase 0.3 m, S path of radius 1 m, start 0.3 m off")
    for v in (0.5, 1.0):
        for delay in (0.0, 0.1):
            for kind, kw in (("stanley", {}), ("pursuit", {})):
                log = drive_car(kind, v=v, delay=delay, **kw)
                ref = log[:, 4] if kind == "stanley" else log[:, 6]
                late = log[:, 0] * v > 2.0
                print(f"  {kind:8s} v {v}, delay {delay}: rms {1e3 * np.sqrt((ref[late] ** 2).mean()):5.1f} mm, "
                      f"worst {1e3 * np.abs(ref[late]).max():5.1f} mm, steering travel "
                      f"{np.abs(np.diff(log[:, 5])).sum():.2f} rad")
    straight = np.column_stack([np.arange(0, 8, 0.02), np.zeros(400), np.zeros(400)])
    log = drive_car("stanley", v=0.5, e0=0.05, k=1.0, path=straight)
    t63 = log[np.argmax(log[:, 4] < 0.05 / math.e), 0]
    print(f"  straight line, 0.05 m off, k = 1: offset falls to 1/e after {t63:.2f} s (theory 1/k = 1 s, "
          f"{(0.5 + 0.1) / 0.5:.2f} s with k_soft)")


SECTIONS = dict(filter=show_filter, bfs=show_bfs, bug=show_bug, rls=show_rls, edt=show_edt, apf=show_apf, vfh=show_vfh,
                stanley=show_stanley)

if __name__ == "__main__":
    for section in sys.argv[1:] or SECTIONS:
        SECTIONS[section]()
