#!/usr/bin/env python3
"""Lessons 11.4, 14.2, 14.6, 18.3, 21.6, 22.4, 22.5, 23.2, 23.3: advanced algorithms. TSDF, Q-learning, CBS, ORCA, control barrier functions, iLQR, EKF-SLAM,
optical flow and two-view geometry, IMU preintegration.

Run from the repo root to print every number used in the chapter:
    python3 docs/scripts/advanced_algorithms.py
    python3 docs/scripts/advanced_algorithms.py cbs orca      # one section: tsdf rl cbs orca cbf ilqr slam vision imu
Units are SI (m, rad, s). Grids are indexed [row, column] = [y, x]. Requires numpy.
"""
import heapq
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from basic_algorithms import STEPS4, post_field, u_trap, wavefront, wrap  # noqa: E402
from handeye_axxb import rot_exp, rot_log, skew  # noqa: E402

ROOM = np.array([[-2.0, -1.5], [3.0, -1.5], [3.0, 1.0], [1.5, 1.0], [1.5, 2.0], [-2.0, 2.0]])


def cast(origin, angles, poly=ROOM):
    """Range to the walls of a polygon for rays from `origin`."""
    d = np.stack([np.cos(angles), np.sin(angles)], axis=1)
    r = np.full(len(angles), np.inf)
    for p, q in zip(poly - origin, np.roll(poly, -1, axis=0) - origin):
        e = q - p
        den = d[:, 0] * e[1] - d[:, 1] * e[0]
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (p[0] * e[1] - p[1] * e[0]) / den
            s = (p[0] * d[:, 1] - p[1] * d[:, 0]) / den
        ok = (t > 0) & (s >= 0) & (s <= 1)
        r[ok] = np.minimum(r[ok], t[ok])
    return r


def wall_distance(p, poly=ROOM):
    """Distance from points (n, 2) to the polygon outline."""
    best = np.full(len(p), np.inf)
    for a, b in zip(poly, np.roll(poly, -1, axis=0)):
        t = np.clip((p - a) @ (b - a) / ((b - a) @ (b - a)), 0, 1)
        best = np.minimum(best, np.linalg.norm(p - a - t[:, None] * (b - a), axis=1))
    return best


# --8<-- [start:tsdf]
class Tsdf:
    """2D truncated signed distance field: positive in free space, zero on the wall, negative behind it."""

    def __init__(self, low, high, cell, trunc):
        self.low, self.cell, self.trunc = np.asarray(low, float), cell, trunc
        nx, ny = np.ceil((np.asarray(high) - low) / cell).astype(int)
        self.D, self.W = np.full((ny, nx), 1.0), np.zeros((ny, nx))
        x, y = self.low[0] + cell * np.arange(nx), self.low[1] + cell * np.arange(ny)
        self.x, self.y = np.meshgrid(x, y)

    def integrate(self, origin, ranges):
        """One 360 deg scan with evenly spaced beams from -pi. Projective distance: measured along the beam."""
        n = len(ranges)
        dx, dy = self.x - origin[0], self.y - origin[1]
        beam = np.rint((np.arctan2(dy, dx) + math.pi) * n / (2 * math.pi)).astype(int) % n
        sdf = ranges[beam] - np.hypot(dx, dy)
        seen = sdf > -self.trunc                                # further behind the wall nothing was measured
        d = np.minimum(1.0, sdf[seen] / self.trunc)
        w = self.W[seen]
        self.D[seen] = (w * self.D[seen] + d) / (w + 1)         # running mean
        self.W[seen] = w + 1

    def surface(self):
        """Zero crossings between neighbours, by linear interpolation. Points (n, 2)."""
        out = []
        for axis, step in ((1, (self.cell, 0)), (0, (0, self.cell))):
            a = (slice(None), slice(None, -1)) if axis else (slice(None, -1), slice(None))
            b = (slice(None), slice(1, None)) if axis else (slice(1, None), slice(None))
            da, db = self.D[a], self.D[b]
            hit = (self.W[a] > 0) & (self.W[b] > 0) & (da * db < 0) & (np.abs(da - db) < 1.5)
            t = da[hit] / (da[hit] - db[hit])
            out.append(np.column_stack([self.x[a][hit] + t * step[0], self.y[a][hit] + t * step[1]]))
        return np.vstack(out)
# --8<-- [end:tsdf]


def tsdf_run(scans, cell=0.05, trunc=0.15, sigma=0.02, seed=0, n=720):
    """Returns (rms surface error, rms error of the end points snapped to cell centres), both in metres."""
    rng = np.random.default_rng(seed)
    f, ends = Tsdf((-2.4, -1.9), (3.4, 2.4), cell, trunc), []
    a = np.linspace(-math.pi, math.pi, n, endpoint=False)
    for _ in range(scans):
        o = rng.uniform((-1.0, -0.8), (1.0, 0.6))
        r = cast(o, a) + rng.normal(0, sigma, n)
        f.integrate(o, r)
        ends.append(o + r[:, None] * np.stack([np.cos(a), np.sin(a)], axis=1))
    centres = np.unique(np.rint((np.vstack(ends) - f.low) / cell), axis=0) * cell + f.low
    e = wall_distance(f.surface())
    return math.sqrt((e ** 2).mean()), math.sqrt((wall_distance(centres) ** 2).mean())


def show_tsdf():
    print("11.4 TSDF of the L-shaped room, cells of 5 cm, truncation 15 cm, range noise 20 mm")
    for scans in (1, 4, 16, 64):
        r = np.array([tsdf_run(scans, seed=s) for s in range(10)])
        print(f"  {scans:2d} scans: surface error {1e3 * r[:, 0].mean():.1f} mm, occupied cells {1e3 * r[:, 1].mean():.1f} mm")
    for trunc in (0.03, 0.06, 0.15, 0.4):
        r = np.mean([tsdf_run(16, trunc=trunc, seed=s)[0] for s in range(10)])
        print(f"  16 scans, truncation {trunc:.2f} m: {1e3 * r:.1f} mm")
    d, w = 0.0, 0
    for z in (0.04, 0.10, 0.07):
        d, w = (w * d + z) / (w + 1), w + 1
        print(f"  hand example, new distance {z:.2f} m: mean {d:.4f}, weight {w}")


# --8<-- [start:rl]
ACTIONS = ((0, 1), (1, 0), (0, -1), (-1, 0))                   # right, down, left, up
WORLD = ["....#....",
         "..#.#.#..",
         "S.#...#.G",
         "..#.#.#..",
         "XXXXXXXXX"]


class Grid:
    """Slippery floor: with probability slip the robot moves sideways instead. X is a drop, G the goal."""

    def __init__(self, rows=WORLD, slip=0.2, gamma=0.95):
        self.rows, self.slip, self.gamma = rows, slip, gamma
        self.states = [(j, i) for j, r in enumerate(rows) for i, c in enumerate(r) if c != "#"]
        self.index = {s: k for k, s in enumerate(self.states)}
        n = len(self.states)
        self.P, self.R = np.zeros((4, n, n)), np.zeros((4, n))
        self.end = np.array([rows[j][i] in "XG" for j, i in self.states])
        for k, s in enumerate(self.states):
            for a in range(4):
                for b, p in ((a, 1 - slip), ((a + 1) % 4, slip / 2), ((a - 1) % 4, slip / 2)):
                    if self.end[k]:
                        continue                                # nothing happens after the end
                    v = (s[0] + ACTIONS[b][0], s[1] + ACTIONS[b][1])
                    t = self.index.get(v, k)                    # walls and the border push back
                    self.P[a, k, t] += p
                    self.R[a, k] += p * self.reward(t)

    def reward(self, t):
        c = self.rows[self.states[t][0]][self.states[t][1]]
        return {"G": 10.0, "X": -10.0}.get(c, -0.1)


def value_iteration(grid, tol=1e-9):
    """Returns (V, Q, list of largest changes)."""
    V, change = np.zeros(len(grid.states)), []
    while not change or change[-1] > tol:
        Q = grid.R + grid.gamma * grid.P @ V                    # one row per action
        new = Q.max(axis=0)
        change.append(np.abs(new - V).max())
        V = new
    return V, Q, change


def q_learning(grid, episodes, rng, eps=0.2, power=0.7, horizon=100):
    """Learns from single transitions only. Step size 1 / visits^power."""
    n = len(grid.states)
    Q, visits, samples = np.zeros((4, n)), np.zeros((4, n)), 0
    starts = np.flatnonzero(~grid.end)
    for _ in range(episodes):
        s = int(rng.choice(starts))
        for _ in range(horizon):
            a = int(rng.integers(4)) if rng.random() < eps else int(Q[:, s].argmax())
            t = int(rng.choice(n, p=grid.P[a, s]))
            r = grid.reward(t)
            visits[a, s] += 1
            target = r + (0 if grid.end[t] else grid.gamma * Q[:, t].max())
            Q[a, s] += (target - Q[a, s]) / visits[a, s] ** power
            s, samples = t, samples + 1
            if grid.end[s]:
                break
    return Q, samples


def policy_value(grid, policy):
    """Exact value of a policy: solve (I - gamma P) V = R."""
    k = np.arange(len(policy))
    return np.linalg.solve(np.eye(len(policy)) - grid.gamma * grid.P[policy, k], grid.R[policy, k])
# --8<-- [end:rl]


def draw_policy(grid, policy):
    out = [list(r) for r in grid.rows]
    for k, (j, i) in enumerate(grid.states):
        if not grid.end[k]:
            out[j][i] = ">v<^"[policy[k]]
    return ["".join(r) for r in out]


def show_rl():
    g = Grid()
    V, Q, change = value_iteration(g)
    s0 = g.index[(2, 0)]
    print(f"18.3 value iteration: {len(change)} sweeps, value at the start {V[s0]:.3f}; "
          f"change shrinks by {change[30] / change[29]:.3f} per sweep (bound gamma = {g.gamma})")
    for a, b in zip(draw_policy(g, Q.argmax(axis=0)), draw_policy(Grid(slip=0.0), value_iteration(Grid(slip=0.0))[1].argmax(axis=0))):
        print(f"    slip 0.2: {a}    no slip: {b}")
    blind = value_iteration(Grid(slip=0.0))[1].argmax(axis=0)
    print(f"  the no-slip policy on the slippery floor is worth {policy_value(g, blind)[s0]:.3f} at the start")
    for episodes in (100, 300, 1000, 3000, 10000):
        loss, used = [], []
        for seed in range(5):
            q, samples = q_learning(g, episodes, np.random.default_rng(seed))
            loss.append(V[s0] - policy_value(g, q.argmax(axis=0))[s0])
            used.append(samples)
        print(f"  Q-learning, {episodes:5d} episodes ({np.mean(used):7.0f} steps): the greedy policy loses {np.mean(loss):.3f} "
              f"(worst seed {max(loss):.3f})")


# --8<-- [start:cbs]
def space_time_astar(blocked, h, start, goal, vertex, edge, horizon):
    """Shortest path with waiting. vertex: {(cell, t)}, edge: {(from, to, t of arrival)} that are forbidden."""
    last = max((t for c, t in vertex if c == goal), default=-1)     # the goal must stay free from then on
    heap, seen = [(h[start], 0, start, None)], {}
    while heap:
        f, t, c, before = heapq.heappop(heap)
        if (c, t) in seen:
            continue
        seen[c, t] = before
        if c == goal and t > last:
            path, key = [], (c, t)
            while key is not None:
                path.append(key[0])
                key = seen[key]
            return path[::-1]
        if t >= horizon:
            continue
        for dj, di in STEPS4 + ((0, 0),):
            v = (c[0] + dj, c[1] + di)
            if not (0 <= v[0] < blocked.shape[0] and 0 <= v[1] < blocked.shape[1]) or blocked[v]:
                continue
            if (v, t + 1) in vertex or (c, v, t + 1) in edge or (v, t + 1) in seen:
                continue
            heapq.heappush(heap, (t + 1 + h[v], t + 1, v, (c, t)))
    return None


def at(path, t):
    return path[min(t, len(path) - 1)]


def first_conflict(paths):
    """(robot a, robot b, constraint for a, constraint for b), or None."""
    for t in range(max(map(len, paths))):
        where = {}
        for k, p in enumerate(paths):
            c = at(p, t)
            if c in where:
                return where[c], k, ("vertex", (c, t)), ("vertex", (c, t))
            where[c] = k
        for a, p in enumerate(paths):
            if t and at(p, t) != at(p, t - 1):
                b = next((k for k, q in enumerate(paths) if k > a and at(q, t) == at(p, t - 1) and at(q, t - 1) == at(p, t)), None)
                if b is not None:                               # they swap places
                    u, v = at(p, t - 1), at(p, t)
                    return a, b, ("edge", (u, v, t)), ("edge", (v, u, t))
    return None


def cbs(blocked, starts, goals, limit=20000):
    """Conflict-Based Search, optimal in the sum of arrival times. Returns (paths, cost, nodes expanded)."""
    n, horizon = len(starts), int((~blocked).sum()) + 40
    h = [wavefront(blocked, g) for g in goals]

    def plan(k, rules):
        mine = [(kind, what) for who, kind, what in rules if who == k]
        return space_time_astar(blocked, h[k], starts[k], goals[k], {w for kind, w in mine if kind == "vertex"},
                                {w for kind, w in mine if kind == "edge"}, horizon)

    root = [plan(k, ()) for k in range(n)]
    heap, count, expanded = [(sum(len(p) - 1 for p in root), 0, (), root)], 1, 0
    while heap and expanded < limit:
        cost, _, rules, paths = heapq.heappop(heap)
        expanded += 1
        clash = first_conflict(paths)
        if clash is None:
            return paths, cost, expanded
        for who, rule in ((clash[0], clash[2]), (clash[1], clash[3])):
            more = rules + ((who, *rule),)                      # branch: one of the two must give way
            new = plan(who, more)
            if new is not None:
                child = paths[:who] + [new] + paths[who + 1:]
                heapq.heappush(heap, (sum(len(p) - 1 for p in child), count, more, child))
                count += 1
    return None, math.inf, expanded


def prioritized(blocked, starts, goals, order):
    """Plan one robot after the other; the earlier ones are moving obstacles."""
    n, horizon = len(starts), int((~blocked).sum()) + 40
    paths, vertex, edge = [None] * n, set(), set()
    for k in order:
        p = space_time_astar(blocked, wavefront(blocked, goals[k]), starts[k], goals[k], vertex, edge, horizon)
        if p is None:
            return None, math.inf
        paths[k] = p
        for t in range(horizon + 1):
            vertex.add((at(p, t), t))
            if t and at(p, t) != at(p, t - 1):
                edge.add((at(p, t), at(p, t - 1), t))
    return paths, sum(len(p) - 1 for p in paths)
# --8<-- [end:cbs]


def corridor():
    """One-lane corridor with a bay; the robots must swap ends."""
    b = np.array([[c == "#" for c in r] for r in ("###.###", ".......")])
    return b, [(1, 0), (1, 6)], [(1, 6), (1, 0)]


def fleet(seed, k, size=8, density=0.2):
    """Random map with k robots whose goals can be reached."""
    rng = np.random.default_rng(seed)
    while True:
        b = rng.random((size, size)) < density
        free = [tuple(int(x) for x in c) for c in np.argwhere(~b)]
        pick = rng.permutation(len(free))[:2 * k]
        starts, goals = [free[i] for i in pick[:k]], [free[i] for i in pick[k:]]
        if len(goals) == k and all(wavefront(b, g)[s] >= 0 for s, g in zip(starts, goals)):
            return b, starts, goals


def show_cbs(maps=30):
    b, s, g = corridor()
    paths, cost, nodes = cbs(b, s, g)
    print(f"23.2 corridor of 7 cells with one bay, two robots swap ends: CBS cost {cost} after {nodes} nodes; "
          f"alone they would need {6 + 6}")
    print(f"  prioritized planning: order 0,1 cost {prioritized(b, s, g, (0, 1))[1]}, order 1,0 cost {prioritized(b, s, g, (1, 0))[1]}")
    for k in (4, 6, 8, 10):
        rows, failed, late = [], 0, 0
        for seed in range(maps):
            b, s, g = fleet(seed, k)
            free = sum(int(wavefront(b, q)[p]) for p, q in zip(s, g))
            _, best, nodes = cbs(b, s, g, limit=3000)
            _, prio = prioritized(b, s, g, range(k))
            late += best == math.inf
            failed += prio == math.inf
            if best < math.inf and prio < math.inf:
                rows.append((free, best, prio, nodes))
        r = np.array(rows, float)
        print(f"  {k:2d} robots on 8 x 8, {maps} maps: CBS gives up on {late}; prioritized fails on {failed}; on the other {len(r)}: "
              f"CBS {100 * (r[:, 1].sum() / r[:, 0].sum() - 1):.1f} % and prioritized {100 * (r[:, 2].sum() / r[:, 0].sum() - 1):.1f} % "
              f"above driving alone; nodes median {np.median(r[:, 3]):.0f}, worst {r[:, 3].max():.0f}")


# --8<-- [start:orca]
def det(a, b):
    return a[0] * b[1] - a[1] * b[0]


def orca_line(p, v, r, p2, v2, r2, tau, dt):
    """Half-plane of allowed velocities (point, direction; allowed side: left) for one neighbour."""
    x, u_rel, rr = p2 - p, v - v2, r + r2
    if x @ x > rr * rr:                                         # not touching: cone cut off by a disc of radius rr / tau
        w = u_rel - x / tau
        if w @ x < 0 and (w @ x) ** 2 > rr * rr * (w @ w):      # closest to the disc
            size = np.linalg.norm(w)
            n = w / size
            direction, u = np.array([n[1], -n[0]]), (rr / tau - size) * n
        else:                                                   # closest to a leg of the cone
            leg = math.sqrt(x @ x - rr * rr)
            if det(x, w) > 0:
                direction = np.array([x[0] * leg - x[1] * rr, x[0] * rr + x[1] * leg]) / (x @ x)
            else:
                direction = -np.array([x[0] * leg + x[1] * rr, -x[0] * rr + x[1] * leg]) / (x @ x)
            u = (u_rel @ direction) * direction - u_rel
    else:                                                       # already overlapping: get out within one step
        w = u_rel - x / dt
        size = max(np.linalg.norm(w), 1e-9)
        n = w / size
        direction, u = np.array([n[1], -n[0]]), (rr / dt - size) * n
    return v + u / 2, direction                                 # each robot takes half of the change


def on_line(lines, k, vmax, goal, along=False):
    """Best point of line k inside the disc |v| <= vmax and the half-planes before k; None if empty."""
    q, d = lines[k]
    disc = (q @ d) ** 2 + vmax * vmax - q @ q
    if disc < 0:
        return None
    lo, hi = -(q @ d) - math.sqrt(disc), -(q @ d) + math.sqrt(disc)
    for q2, d2 in lines[:k]:
        den, num = det(d, d2), det(d2, q - q2)
        if abs(den) < 1e-9:
            if num < 0:
                return None
            continue
        t = num / den
        lo, hi = (lo, min(hi, t)) if den >= 0 else (max(lo, t), hi)
        if lo > hi:
            return None
    t = (hi if goal @ d > 0 else lo) if along else min(hi, max(lo, d @ (goal - q)))
    return q + t * d


def solve_velocity(lines, vmax, goal, along=False):
    """2D linear program, one line after another. Returns (v, index of the first line that failed)."""
    if along:
        v = goal * vmax
    else:
        v = goal if goal @ goal <= vmax * vmax else goal * vmax / np.linalg.norm(goal)
    for k, (q, d) in enumerate(lines):
        if det(d, q - v) > 0:                                   # v is on the forbidden side
            new = on_line(lines, k, vmax, goal, along)
            if new is None:
                return v, k
            v = new
    return v, len(lines)


def least_violation(lines, first, vmax, v):
    """No velocity satisfies all lines: minimize the largest violation."""
    worst = 0.0
    for k in range(first, len(lines)):
        q, d = lines[k]
        if det(d, q - v) <= worst:
            continue
        cut = []
        for q2, d2 in lines[:k]:
            den = det(d, d2)
            if abs(den) < 1e-9:
                if d @ d2 > 0:
                    continue
                point = (q + q2) / 2
            else:
                point = q + det(d2, q - q2) / den * d
            diff = d2 - d
            cut.append((point, diff / np.linalg.norm(diff)))
        new, failed = solve_velocity(cut, vmax, np.array([-d[1], d[0]]), along=True)
        if failed == len(cut):
            v = new
        worst = det(d, q - v)
    return v


def orca(p, v, prefer, radius, vmax, tau=3.0, dt=0.1):
    """New velocities of all robots; each one uses only positions and velocities it can see."""
    out = []
    for i in range(len(p)):
        others = sorted((k for k in range(len(p)) if k != i), key=lambda k: np.linalg.norm(p[k] - p[i]))
        lines = [orca_line(p[i], v[i], radius, p[k], v[k], radius, tau, dt) for k in others]
        new, failed = solve_velocity(lines, vmax, prefer[i])
        out.append(new if failed == len(lines) else least_violation(lines, failed, vmax, new))
    return np.array(out)
# --8<-- [end:orca]


def crossing(n, method="orca", radius=0.2, vmax=0.5, ring=2.5, seconds=60, dt=0.1, tau=3.0, seed=0, tilt=0.0):
    """n robots on a circle swap to the opposite side. tilt [rad]: everybody aims a little to the right of the goal
    while it is more than 0.5 m away. Returns (positions over time, smallest gap)."""
    rng = np.random.default_rng(seed)
    a = 2 * math.pi * np.arange(n) / n
    p = ring * np.stack([np.cos(a), np.sin(a)], axis=1) + rng.normal(0, 0.02, (n, 2))
    goal, v, log, gap = -p, np.zeros((n, 2)), [p.copy()], math.inf
    for _ in range(int(seconds / dt)):
        prefer = goal - p
        size = np.linalg.norm(prefer, axis=1)[:, None]
        prefer = prefer * np.minimum(1.0 / dt, vmax / np.maximum(size, 1e-9))
        c, s = math.cos(tilt), math.sin(tilt)
        prefer = np.where(size > 0.5, prefer @ np.array([[c, -s], [s, c]]), prefer)      # rows, so this turns right
        v = orca(p, v, prefer, radius, vmax, tau, dt) if method == "orca" else prefer
        p = p + dt * v
        log.append(p.copy())
        d = np.linalg.norm(p[:, None] - p[None], axis=2) + 10 * np.eye(n)
        gap = min(gap, d.min() - 2 * radius)
        if size.max() < 0.05:
            break
    return np.array(log), gap


def show_orca():
    print("23.3 ORCA: robots of radius 0.2 m on a circle of 2.5 m swap sides at 0.5 m/s (straight line: 10 s)")
    for tilt in (0.0, 10.0):
        print(f"  aiming {tilt:.0f} deg to the right of the goal:")
        for n in (2, 6, 10, 16):
            log, gap = crossing(n, tilt=math.radians(tilt))
            way = np.linalg.norm(np.diff(log, axis=0), axis=2).sum(axis=0)
            done = f"all there after {0.1 * (len(log) - 1):.1f} s" if len(log) <= 600 else "still blocked after 60 s"
            print(f"    {n:2d} robots: {done}, smallest gap {1e3 * gap:+.1f} mm, longest way {way.max():.2f} m")
    print(f"  10 robots without ORCA: the gap falls to {1e3 * crossing(10, 'straight')[1]:+.0f} mm")
    for tau in (0.5, 1.0, 3.0, 8.0):
        log, gap = crossing(10, tau=tau, tilt=math.radians(10))
        print(f"  10 robots, horizon {tau:.1f} s: {0.1 * (len(log) - 1):.1f} s, smallest gap {1e3 * gap:+.1f} mm")


# --8<-- [start:cbf]
def nearest_allowed(u, A, b):
    """argmin |x - u|^2 subject to A x >= b in the plane: try 0, 1, then 2 active constraints."""
    if (A @ u >= b - 1e-9).all():
        return u
    best, choice = math.inf, None
    n = len(b)
    trial = [u + (b[i] - A[i] @ u) / (A[i] @ A[i]) * A[i] for i in range(n)]
    trial += [np.linalg.solve(A[[i, j]], b[[i, j]]) for i in range(n) for j in range(i)
              if abs(A[i, 0] * A[j, 1] - A[i, 1] * A[j, 0]) > 1e-9]
    for x in trial:
        if (A @ x >= b - 1e-9).all() and (x - u) @ (x - u) < best:
            best, choice = (x - u) @ (x - u), x
    return choice


def barrier_filter(q, u, posts, distance, alpha):
    """Smallest change of the velocity u that keeps h = |q - c|^2 - distance^2 >= 0 for every post."""
    d = q - posts
    d = d[np.linalg.norm(d, axis=1) < distance + 1.0]           # posts far away never bind
    if len(d) == 0:
        return u
    return nearest_allowed(u, 2 * d, -alpha * ((d ** 2).sum(axis=1) - distance ** 2))


def unicycle_command(u, heading, ahead=0.1):
    """Velocity u of a point `ahead` metres in front of the axle -> (v, w)."""
    c, s = math.cos(heading), math.sin(heading)
    return c * u[0] + s * u[1], (-s * u[0] + c * u[1]) / ahead
# --8<-- [end:cbf]


def drive_cbf(scene, alpha=2.0, use=True, robot=0.18, ahead=0.1, v=0.3, dt=0.05, seconds=90, swirl=0.0):
    """Unicycle that always wants to go straight at the goal. Returns (end, smallest gap, time, path of the axle)."""
    start, goal, posts, radius = scene
    pose = np.array([*start, math.atan2(*(goal - start)[::-1])])
    keep = robot + ahead + radius                               # the disc around the point covers the whole robot
    path, gap = [pose.copy()], math.inf
    for n in range(int(seconds / dt)):
        q = pose[:2] + ahead * np.array([math.cos(pose[2]), math.sin(pose[2])])
        e = goal - q
        u = e * min(1.0, v / max(np.linalg.norm(e), 1e-9))
        if swirl:                                               # a little sideways wish breaks the balance point
            u = u + swirl * np.array([-u[1], u[0]])
        if use:
            u = barrier_filter(q, u, posts, keep, alpha)
            if u is None:
                return "no solution", gap, n * dt, np.array(path)
        lin, ang = unicycle_command(u, pose[2], ahead)
        pose = pose + dt * np.array([lin * math.cos(pose[2]), lin * math.sin(pose[2]), ang])
        path.append(pose.copy())
        gap = min(gap, np.linalg.norm(pose[:2] - posts, axis=1).min() - radius - robot)
        if np.linalg.norm(e) < 0.1:
            return "arrived", gap, n * dt, np.array(path)
    return "stuck", gap, seconds, np.array(path)


def show_cbf():
    one = np.array([0.0, 0.0]), np.array([4.0, 0.0]), np.array([[2.0, 0.05]]), 0.15
    print("22.5 barrier filter; a post stands 5 cm beside the straight way of a unicycle")
    end, gap, _, _ = drive_cbf(one, use=False)
    print(f"  no filter: {end}, smallest gap {1e3 * gap:+.0f} mm")
    for alpha in (0.5, 1.0, 2.0, 5.0, 20.0):
        end, gap, t, path = drive_cbf(one, alpha)
        first = path[np.argmax(np.abs(path[:, 1]) > 0.01), 0]
        print(f"  alpha {alpha:4.1f} 1/s: {end} after {t:.1f} s, smallest gap {1e3 * gap:+.0f} mm, starts to turn at x = {first:.2f} m")
    for alpha, dt in ((2.0, 0.2), (5.0, 0.2), (20.0, 0.2)):
        end, gap, t, _ = drive_cbf(one, alpha, dt=dt)
        print(f"  alpha {alpha:4.1f}, control period {dt} s: {end}, smallest gap {1e3 * gap:+.0f} mm")
    ahead = one[0], one[1], np.array([[2.0, 0.0]]), 0.15
    for name, scene in (("post exactly on the way", ahead), ("U trap of lesson 16.2", u_trap())):
        for swirl in (0.0, 0.3):
            end, gap, t, path = drive_cbf(scene, swirl=swirl)
            print(f"  {name}, sideways wish {100 * swirl:.0f} %: {end} after {t:.0f} s at ({path[-1, 0]:.2f}, {path[-1, 1]:.2f}), "
                  f"smallest gap {1e3 * gap:+.0f} mm")
    for name, kw in (("no filter", dict(use=False)), ("filter", {})):
        ends, gaps = [], []
        for seed in range(100):
            end, gap, _, _ = drive_cbf(post_field(np.random.default_rng(seed)), **kw)
            ends.append(end)
            gaps.append(gap)
        print(f"  100 post fields of lesson 16.2, {name}: arrived {ends.count('arrived')}, stuck {ends.count('stuck')}, "
              f"touched a post {sum(g < 0 for g in gaps)}, smallest gap {1e3 * min(gaps):+.0f} mm")
    q, u = np.array([-1.0, 0.0]), np.array([0.3, 0.0])
    print(f"  hand example: q = (-1, 0), post at 0, distance 0.8, alpha 0.5, wish 0.3 m/s -> "
          f"{barrier_filter(q, u, np.zeros((1, 2)), 0.8, 0.5)[0]:.3f} m/s")


# --8<-- [start:ilqr]
class Parking:
    """Unicycle with state (x, y, heading, v) and input (acceleration, turn rate), N steps, soft round obstacles."""

    def __init__(self, goal, posts, clear, N=60, dt=0.1):
        self.goal, self.posts, self.clear, self.N, self.dt = goal, posts, clear, N, dt
        self.R, self.Qf, self.w = np.diag([0.5, 0.2]), np.diag([100.0, 100.0, 40.0, 40.0]), 200.0

    def f(self, x, u):
        c, s = math.cos(x[2]), math.sin(x[2])
        return x + self.dt * np.array([x[3] * c, x[3] * s, u[1], u[0]])

    def jac(self, x, u):
        c, s, dt = math.cos(x[2]), math.sin(x[2]), self.dt
        A = np.eye(4)
        A[0, 2:], A[1, 2:] = (-dt * x[3] * s, dt * c), (dt * x[3] * c, dt * s)
        return A, np.array([[0, 0], [0, 0], [0, dt], [dt, 0.0]])

    def inside(self, x):
        """How deep the centre is inside the forbidden disc of each post, and the unit vectors away from the posts."""
        d = x[:2] - self.posts
        r = np.linalg.norm(d, axis=1)
        return np.maximum(0.0, self.clear - r), d / r[:, None]

    def stage(self, x, u):
        """Cost, gradient and Gauss-Newton Hessian of one step."""
        depth, n = self.inside(x)
        lx, lxx = np.zeros(4), np.zeros((4, 4))
        lx[:2] = -self.w * depth @ n
        lxx[:2, :2] = self.w * (n[depth > 0].T @ n[depth > 0])
        return self.dt * u @ self.R @ u / 2 + self.w * (depth ** 2).sum() / 2, lx, self.dt * self.R @ u, lxx

    def final(self, x):
        e = x - self.goal
        return e @ self.Qf @ e / 2, self.Qf @ e

    def rollout(self, x0, U):
        X = [x0]
        for u in U:
            X.append(self.f(X[-1], u))
        X = np.array(X)
        return X, sum(self.stage(x, u)[0] for x, u in zip(X, U)) + self.final(X[-1])[0]


def ilqr(task, x0, U, iters=100, tol=1e-6):
    """Returns (X, U, feedback gains, cost after every iteration)."""
    X, J = task.rollout(x0, U)
    mu, history = 1e-6, [J]
    for _ in range(iters):
        Vx, Vxx = task.final(X[-1])[1], task.Qf
        k, K, gain1, gain2, ok = [None] * len(U), [None] * len(U), 0.0, 0.0, True
        for t in range(len(U) - 1, -1, -1):                     # backward: a quadratic model of the cost to go
            A, B = task.jac(X[t], U[t])
            _, lx, lu, lxx = task.stage(X[t], U[t])
            Qx, Qu = lx + A.T @ Vx, lu + B.T @ Vx
            Qxx, Qux = lxx + A.T @ Vxx @ A, B.T @ Vxx @ A
            Quu = task.dt * task.R + B.T @ Vxx @ B + mu * np.eye(len(Qu))
            inv = np.linalg.inv(Quu)
            k[t], K[t] = -inv @ Qu, -inv @ Qux
            Vx = Qx + K[t].T @ Quu @ k[t] + K[t].T @ Qu + Qux.T @ k[t]
            Vxx = Qxx + K[t].T @ Quu @ K[t] + K[t].T @ Qux + Qux.T @ K[t]
            Vxx = (Vxx + Vxx.T) / 2
            gain1, gain2 = gain1 + k[t] @ Qu, gain2 + k[t] @ Quu @ k[t] / 2
        for step in 0.5 ** np.arange(12):                       # forward: real dynamics, with feedback
            x, Xn, Un = x0, [x0], []
            for t in range(len(U)):
                Un.append(U[t] + step * k[t] + K[t] @ (x - X[t]))
                x = task.f(x, Un[-1])
                Xn.append(x)
            Un = np.array(Un)
            _, new = task.rollout(x0, Un)
            if J - new > -1e-4 * (step * gain1 + step * step * gain2):
                break
        else:                                                   # no step helps: trust the model less
            mu = max(mu * 10, 1e-4)
            if mu > 1e6:
                break
            continue
        done = J - new < tol * J
        X, U, J, mu = np.array(Xn), Un, new, mu / 10
        history.append(J)
        if done:
            break
    return X, U, K, history
# --8<-- [end:ilqr]


def total_gradient(task, x0, U):
    """Exact gradient of the cost with respect to all inputs, by the adjoint equation."""
    X, _ = task.rollout(x0, U)
    lam, g = task.final(X[-1])[1], np.empty_like(U)
    for t in range(len(U) - 1, -1, -1):
        A, B = task.jac(X[t], U[t])
        _, lx, lu, _ = task.stage(X[t], U[t])
        g[t], lam = lu + B.T @ lam, lx + A.T @ lam
    return g


def gradient_descent(task, x0, U, iters):
    """Steepest descent with backtracking, for comparison."""
    _, J = task.rollout(x0, U)
    history, step = [J], 1e-2
    for _ in range(iters):
        g = total_gradient(task, x0, U)
        step *= 2
        while task.rollout(x0, U - step * g)[1] > J - 1e-4 * step * (g ** 2).sum():
            step /= 2
        U = U - step * g
        J = task.rollout(x0, U)[1]
        history.append(J)
    return U, history


def parking_task():
    return Parking(np.array([3.0, 1.0, 0.0, 0.0]), np.array([[1.2, 0.35], [2.1, 0.9]]), 0.45), np.zeros(4)


def first_guess(task, turn=0.0):
    """Creep forward; turn at a constant rate during the first second."""
    U = np.zeros((task.N, 2))
    U[:, 0], U[:10, 1] = 0.05, turn
    return U


def show_ilqr():
    task, x0 = parking_task()
    X, U, K, history = ilqr(task, x0, first_guess(task))
    depth = max(task.inside(x)[0].max() for x in X)
    print(f"22.4 iLQR: unicycle to (3, 1, 0 deg, stop) in 6 s past two posts; {len(history) - 1} iterations")
    print("  cost: " + ", ".join(f"{h:.3f}" for h in history[:12]) + (f", ... {history[-1]:.4f}" if len(history) > 12 else ""))
    print(f"  end error {1e3 * np.linalg.norm(X[-1, :2] - task.goal[:2]):.1f} mm, {math.degrees(abs(X[-1, 2])):.2f} deg, {X[-1, 3]:+.4f} m/s; "
          f"deepest cut into the 0.45 m zone {1e3 * depth:.1f} mm; largest gradient left {np.abs(total_gradient(task, x0, U)).max():.1e}")
    def sides(X):
        return " and ".join("below" if X[np.abs(X[:, 0] - c[0]).argmin(), 1] < c[1] else "above" for c in task.posts)

    slow_U, slow = gradient_descent(task, x0, first_guess(task), 2000)
    print(f"  passes {sides(X)} the posts")
    for name, guess in (("turning right", first_guess(task, -0.3)), ("turning left", first_guess(task, 0.3)),
                        ("from gradient descent", slow_U)):
        Xs, _, _, h = ilqr(task, x0, guess)
        print(f"  first guess {name}: cost {h[-1]:.3f} after {len(h) - 1} iterations, passes {sides(Xs)} the posts")
    for n in (10, 100, 1000, 2000):
        print(f"  gradient descent after {n:4d} steps: cost {slow[n]:.3f}")
    rng = np.random.default_rng(0)
    ends = {True: [], False: []}
    for _ in range(200):                                        # the same plan, pushed at the start
        push = rng.normal(0, [0.05, 0.05, 0.05, 0.05])
        for use in ends:
            x = x0 + push
            for t in range(task.N):
                x = task.f(x, U[t] + (K[t] @ (x - X[t]) if use else 0))
            ends[use].append(np.linalg.norm(x[:2] - task.goal[:2]))
    print(f"  start pushed by 5 cm / 0.05 rad / 0.05 m/s: end error {1e3 * np.mean(ends[False]):.0f} mm open loop, "
          f"{1e3 * np.mean(ends[True]):.0f} mm with the gains K")


# --8<-- [start:ekfslam]
class EkfSlam:
    """State: robot (x, y, heading), then two numbers per landmark. Associations are known."""

    def __init__(self, q=(0.02, 0.02), r=(0.05, 0.02)):
        self.x, self.P, self.slot, self.q, self.R = np.zeros(3), np.zeros((3, 3)), {}, q, np.diag(np.square(r))

    def predict(self, ds, dth):
        """Odometry step: distance and turn, noise proportional to each plus a little."""
        th = self.x[2] + dth / 2
        c, s = math.cos(th), math.sin(th)
        self.x[:3] += [ds * c, ds * s, dth]
        F = np.array([[1, 0, -ds * s], [0, 1, ds * c], [0, 0, 1]])
        G = np.array([[c, -ds * s / 2], [s, ds * c / 2], [0, 1]])
        Q = np.diag([(self.q[0] * abs(ds)) ** 2 + 1e-8, (self.q[1] * abs(dth)) ** 2 + (0.02 * ds) ** 2 + 1e-8])
        self.P[:3, :3] = F @ self.P[:3, :3] @ F.T + G @ Q @ G.T
        self.P[:3, 3:] = F @ self.P[:3, 3:]                     # landmarks do not move, only the cross terms change
        self.P[3:, :3] = self.P[:3, 3:].T

    def add(self, ident, z):
        """New landmark: its uncertainty comes from the robot pose and from the measurement."""
        a = self.x[2] + z[1]
        c, s, n = math.cos(a), math.sin(a), len(self.x)
        Gx = np.array([[1, 0, -z[0] * s], [0, 1, z[0] * c]])
        Gz = np.array([[c, -z[0] * s], [s, z[0] * c]])
        P = np.zeros((n + 2, n + 2))
        P[:n, :n] = self.P
        P[n:, :n] = Gx @ self.P[:3]
        P[:n, n:] = P[n:, :n].T
        P[n:, n:] = Gx @ self.P[:3, :3] @ Gx.T + Gz @ self.R @ Gz.T
        self.x, self.P, self.slot[ident] = np.append(self.x, self.x[:2] + z[0] * np.array([c, s])), P, n

    def update(self, ident, z):
        """z = (range, bearing) of one landmark."""
        if ident not in self.slot:
            return self.add(ident, z)
        k = self.slot[ident]
        dx, dy = self.x[k:k + 2] - self.x[:2]
        r2 = dx * dx + dy * dy
        r = math.sqrt(r2)
        cols = [0, 1, 2, k, k + 1]                              # only five columns of H are not zero
        H = np.array([[-dx / r, -dy / r, 0, dx / r, dy / r], [dy / r2, -dx / r2, -1, -dy / r2, dx / r2]])
        PH = self.P[:, cols] @ H.T
        S = H @ PH[cols] + self.R
        e = np.array([z[0] - r, wrap(z[1] - math.atan2(dy, dx) + self.x[2])])
        K = PH @ np.linalg.inv(S)
        self.x = self.x + K @ e
        self.x[2] = wrap(self.x[2])
        self.P = self.P - K @ PH.T
        self.P = (self.P + self.P.T) / 2
# --8<-- [end:ekfslam]


def slam_run(seed, laps=2, noise=(0.05, 0.02), odo=(0.02, 0.02), side=8.0, reach=3.0, n_marks=24):
    """Square loop. Returns dict of errors over time."""
    rng = np.random.default_rng(seed)
    t = np.linspace(0, 1, n_marks, endpoint=False) * 4
    base = np.stack([np.interp(t, [0, 1, 2, 3, 4], [0, side, side, 0, 0]), np.interp(t, [0, 1, 2, 3, 4], [0, 0, side, side, 0])], axis=1)
    marks = base + rng.uniform(-1.2, 1.2, base.shape)
    true, dead, f = np.zeros(3), np.zeros(3), EkfSlam(odo, noise)
    rows, first = [], []
    for step in range(int(laps * 4 * (side / 0.2 + 9))):
        phase = step % int(side / 0.2 + 9)
        ds, dth = (0.2, 0.0) if phase < side / 0.2 else (0.0, math.radians(10))
        seen_ds = ds + rng.normal(0, math.sqrt((odo[0] * abs(ds)) ** 2 + 1e-8))
        seen_dth = dth + rng.normal(0, math.sqrt((odo[1] * abs(dth)) ** 2 + (0.02 * ds) ** 2 + 1e-8))
        th = true[2] + dth / 2
        true = true + [ds * math.cos(th), ds * math.sin(th), dth]
        th = dead[2] + seen_dth / 2
        dead = dead + [seen_ds * math.cos(th), seen_ds * math.sin(th), seen_dth]
        f.predict(seen_ds, seen_dth)
        for k, m in enumerate(marks):
            d = m - true[:2]
            if np.linalg.norm(d) < reach:
                f.update(k, (np.linalg.norm(d) + rng.normal(0, noise[0]),
                             wrap(math.atan2(d[1], d[0]) - true[2]) + rng.normal(0, noise[1])))
        e = np.array([*(f.x[:2] - true[:2]), wrap(f.x[2] - true[2])])
        rows.append((np.linalg.norm(e[:2]), np.linalg.norm(dead[:2] - true[:2]), e @ np.linalg.solve(f.P[:3, :3] + 1e-12 * np.eye(3), e),
                     math.sqrt(np.trace(f.P[:2, :2])),
                     math.sqrt(max(np.diag(f.P)[3:].reshape(-1, 2).sum(axis=1)))))
    return np.array(rows), f, marks


def loop_effect(seed=0):
    """Worst landmark std [m]: largest before the loop closes, at the end of lap 1; and mean |correlation| in x."""
    rows, f, _ = slam_run(seed)
    lap = rows[:len(rows) // 2, 4]
    d = np.sqrt(np.diag(f.P))[3:]
    corr = f.P[3:, 3:] / np.outer(d, d)
    return lap.max(), lap[-1], rows[-1, 4], float(np.abs(corr[::2, ::2]).mean())


def show_slam(seeds=20):
    runs = [slam_run(s)[0] for s in range(seeds)]
    lap = len(runs[0]) // 2
    r = np.array(runs)
    print(f"14.2 EKF-SLAM: square loop of 32 m, two laps, 24 landmarks, {seeds} runs")
    for name, part in (("lap 1", slice(0, lap)), ("lap 2", slice(lap, None))):
        print(f"  {name}: position rms {1e2 * np.sqrt((r[:, part, 0] ** 2).mean()):.1f} cm, dead reckoning {1e2 * np.sqrt((r[:, part, 1] ** 2).mean()):.1f} cm, "
              f"mean NEES {r[:, part, 2].mean():.2f} (consistent: 3)")
    b = np.array([loop_effect(s) for s in range(5)])
    print(f"  std of the worst landmark: {1e2 * b[:, 0].mean():.1f} cm before the loop closes, {1e2 * b[:, 1].mean():.1f} cm at the end of lap 1, "
          f"{1e2 * b[:, 2].mean():.1f} cm after lap 2; mean |correlation| of landmark x coordinates {b[:, 3].mean():.2f}")
    bad = np.array([slam_run(s, noise=(0.1, 0.1), odo=(0.1, 0.1), laps=3)[0] for s in range(seeds)])
    third = bad.shape[1] // 3
    print(f"  noisier sensors, three laps: NEES per lap {bad[:, :third, 2].mean():.2f}, {bad[:, third:2 * third, 2].mean():.2f}, "
          f"{bad[:, 2 * third:, 2].mean():.2f}; heading error is what breaks it")
    for n in (100, 1000):
        print(f"  {n} landmarks: P has {(3 + 2 * n) ** 2:,} numbers, {8 * (3 + 2 * n) ** 2 / 1e6:.1f} MB")


# --8<-- [start:klt]
def bilinear(img, x, y):
    """Image value at real coordinates (arrays), clamped at the border."""
    x, y = np.clip(x, 0, img.shape[1] - 1.001), np.clip(y, 0, img.shape[0] - 1.001)
    i, j = x.astype(int), y.astype(int)
    a, b = x - i, y - j
    return (1 - b) * ((1 - a) * img[j, i] + a * img[j, i + 1]) + b * ((1 - a) * img[j + 1, i] + a * img[j + 1, i + 1])


def halve(img):
    """Blur with (1 4 6 4 1)/16 in both axes, then drop every second row and column."""
    for axis in (0, 1):
        p = np.pad(img, [(2, 2) if a == axis else (0, 0) for a in (0, 1)], mode="edge")
        n = img.shape[axis]
        img = sum(w * np.take(p, range(k, k + n), axis=axis) for k, w in enumerate((1, 4, 6, 4, 1))) / 16
    return img[::2, ::2]


def structure(img, x, y, half=7):
    """Patch around (x, y): coordinates, values, gradients and the 2 x 2 matrix G = sum of g g^T."""
    j, i = np.mgrid[-half:half + 1, -half:half + 1]
    X, Y = x + i.ravel(), y + j.ravel()
    gx = (bilinear(img, X + 1, Y) - bilinear(img, X - 1, Y)) / 2
    gy = (bilinear(img, X, Y + 1) - bilinear(img, X, Y - 1)) / 2
    g = np.stack([gx, gy])
    return X, Y, bilinear(img, X, Y), g, g @ g.T


def klt(img0, img1, x, y, levels=4, half=7, iters=20):
    """Displacement (dx, dy) of the patch at (x, y) from img0 to img1. Coarse to fine, inverse compositional."""
    pyramid = [(img0, img1)]
    for _ in range(levels - 1):
        pyramid.append(tuple(halve(im) for im in pyramid[-1]))
    d = np.zeros(2)
    for level in range(levels - 1, -1, -1):
        a, b = pyramid[level]
        X, Y, T, g, G = structure(a, x / 2 ** level, y / 2 ** level, half)
        d = 2 * d if level < levels - 1 else d
        inv = np.linalg.pinv(G)                                 # G comes from the first image: built once
        for _ in range(iters):
            step = inv @ (g @ (T - bilinear(b, X + d[0], Y + d[1])))
            d = d + step
            if step @ step < 1e-8:
                break
    return d
# --8<-- [end:klt]


# --8<-- [start:epipolar]
def essential(a, b):
    """Eight-point algorithm on normalized image points (n, 2): b^T E a = 0, singular values (1, 1, 0)."""
    def scale(p):                                               # Hartley: zero mean, mean distance sqrt 2
        c = p.mean(axis=0)
        s = math.sqrt(2) / np.linalg.norm(p - c, axis=1).mean()
        return np.array([[s, 0, -s * c[0]], [0, s, -s * c[1]], [0, 0, 1]])

    Ta, Tb = scale(a), scale(b)
    A, B = np.column_stack([a, np.ones(len(a))]) @ Ta.T, np.column_stack([b, np.ones(len(b))]) @ Tb.T
    M = np.einsum("ni,nj->nij", B, A).reshape(len(a), 9)
    E = Tb.T @ np.linalg.svd(M)[2][-1].reshape(3, 3) @ Ta
    U, _, Vt = np.linalg.svd(E)
    return U @ np.diag([1.0, 1.0, 0.0]) @ Vt


def triangulate(R, t, a, b):
    """Depths of each point in both cameras from x_b = R x_a + t (least squares on the two rays)."""
    A, B = np.column_stack([a, np.ones(len(a))]) @ R.T, np.column_stack([b, np.ones(len(b))])
    out = [np.linalg.lstsq(np.column_stack([-p, q]), t, rcond=None)[0] for p, q in zip(A, B)]
    return np.array(out)


def pose_from_essential(E, a, b):
    """Of the four factorizations, the one that puts the points in front of both cameras. |t| = 1: no scale."""
    U, _, Vt = np.linalg.svd(E)
    U, Vt = U * np.sign(np.linalg.det(U)), Vt * np.sign(np.linalg.det(Vt))
    W = np.array([[0.0, -1, 0], [1, 0, 0], [0, 0, 1]])
    options = [(U @ w @ Vt, s * U[:, 2]) for w in (W, W.T) for s in (1, -1)]
    return max(options, key=lambda o: (triangulate(*o, a, b) > 0).all(axis=1).sum())
# --8<-- [end:epipolar]


def texture(seed=0, size=160, blobs=900):
    """A smooth random picture as a function of real coordinates."""
    rng = np.random.default_rng(seed)
    c, s = rng.uniform(-40, size + 40, (blobs, 2)), rng.uniform(1.5, 6, blobs)
    w = rng.normal(0, 1, blobs)

    def draw(dx=0.0, dy=0.0, noise=0.0, seed=1):
        j, i = np.mgrid[0:size, 0:size].astype(float)
        img = np.zeros((size, size))
        for (x, y), sk, wk in zip(c, s, w):
            ex, ey = np.exp(-(i[0] - dx - x) ** 2 / (2 * sk * sk)), np.exp(-(j[:, 0] - dy - y) ** 2 / (2 * sk * sk))
            img += wk * ey[:, None] * ex
        return img + np.random.default_rng(seed).normal(0, noise, img.shape)
    return draw


def two_views(rng, n=60, R=None, t=None, sigma=1.0, focal=600.0, flat=False):
    """Random points seen by two cameras. Returns normalized points with `sigma` pixels of noise."""
    R = rot_exp(np.radians([2.0, 6.0, 1.0])) if R is None else R
    t = np.array([0.3, 0.02, 0.05]) if t is None else t
    X = np.column_stack([rng.uniform(-1.5, 1.5, n), rng.uniform(-1, 1, n), np.full(n, 4.0) if flat else rng.uniform(2.5, 6, n)])
    Y = X @ R.T + t
    e = rng.normal(0, sigma / focal, (2, n, 2)) if sigma else np.zeros((2, n, 2))
    return X[:, :2] / X[:, 2:] + e[0], Y[:, :2] / Y[:, 2:] + e[1], R, t, X


def view_errors(rng, **kw):
    a, b, R, t, _ = two_views(rng, **kw)
    Re, te = pose_from_essential(essential(a, b), a, b)
    size = np.linalg.norm(t)
    angle = math.degrees(math.acos(min(1.0, abs(te @ t) / size))) if size else math.nan
    return math.degrees(np.linalg.norm(rot_log(Re @ R.T))), angle


def show_vision():
    print("21.6 optical flow: patch 15 x 15 on a random texture, noise 2 % of its contrast")
    draw = texture()
    first = draw()
    noise = 0.02 * first.std()
    points = [(x, y) for x in range(45, 120, 15) for y in range(45, 120, 15)]
    a = draw(noise=noise, seed=5)
    for shift in ((0.3, -0.4), (2.0, 1.0), (6.0, 4.0), (15.0, 10.0)):
        b = draw(*shift, noise=noise, seed=6)
        row = []
        for levels in (1, 4):
            err = np.array([np.linalg.norm(klt(a, b, x, y, levels) - shift) for x, y in points])
            row.append(f"{levels} level{'s' if levels > 1 else ' '}: {(err < 0.5).sum():2d} of {len(points)} found, median error {np.median(err):.3f} px")
        print(f"  shift {shift}: " + "; ".join(row))
    j, i = np.mgrid[0:80, 0:80].astype(float)

    def edge(dx, dy):
        return np.tanh((i - 40 - dx + 0.3 * (j - 40 - dy)) / 3)
    lam, vec = np.linalg.eigh(structure(edge(0, 0), 40.0, 40.0)[4])
    d = klt(edge(0, 0), edge(1.0, 1.0), 40.0, 40.0, 1)
    n = np.array([1, 0.3]) / math.hypot(1, 0.3)
    print(f"  a straight edge moved by (1, 1): KLT says ({d[0]:.2f}, {d[1]:.2f}); across the edge {d @ n:.3f} of {n @ [1, 1]:.3f} px, "
          f"along it {d @ [-n[1], n[0]]:.3f} of {np.array([-n[1], n[0]]) @ [1, 1]:.3f}; eigenvalues of G {lam[0]:.1e}, {lam[1]:.1f}")
    print("  two views, 60 points at 2.5 to 6 m, baseline 0.3 m, focal length 600 px")
    for sigma in (0.0, 0.2, 0.5, 1.0):
        e = np.array([view_errors(np.random.default_rng(s), sigma=sigma) for s in range(200)])
        print(f"    noise {sigma:.1f} px: rotation {np.median(e[:, 0]):.2f} deg, direction of t {np.median(e[:, 1]):.1f} deg (medians)")
    for base in (0.05, 0.1, 0.3, 1.0):
        e = np.array([view_errors(np.random.default_rng(s), sigma=0.5, t=base * np.array([0.98, 0.07, 0.16])) for s in range(200)])
        print(f"    baseline {base:.2f} m, noise 0.5 px: rotation {np.median(e[:, 0]):.2f} deg, direction of t {np.median(e[:, 1]):.1f} deg")
    e = np.array([view_errors(np.random.default_rng(s), sigma=0.5, flat=True) for s in range(200)])
    print(f"    all points on one wall: rotation {np.median(e[:, 0]):.2f} deg, direction of t {np.median(e[:, 1]):.1f} deg")


# --8<-- [start:preint]
def right_jacobian(w):
    """d exp: rot_exp(w + dw) = rot_exp(w) rot_exp(Jr dw) to first order."""
    a, K = np.linalg.norm(w), skew(w)
    if a < 1e-5:
        return np.eye(3) - K / 2
    return np.eye(3) - (1 - math.cos(a)) / a ** 2 * K + (a - math.sin(a)) / a ** 3 * K @ K


class Preintegrated:
    """Relative motion between two key frames, seen from the first one. Independent of its pose and velocity."""

    def __init__(self, bg, ba, sigma_g=1e-3, sigma_a=1e-2):
        self.bg, self.ba, self.sg, self.sa = np.asarray(bg, float), np.asarray(ba, float), sigma_g, sigma_a
        self.R, self.v, self.p, self.T = np.eye(3), np.zeros(3), np.zeros(3), 0.0
        self.cov = np.zeros((9, 9))                             # order: rotation, velocity, position
        self.J = np.zeros((9, 6))                               # derivative with respect to (bg, ba)

    def add(self, gyro, acc, dt):
        w, a = (gyro - self.bg) * dt, acc - self.ba
        dR, Jr, Ra = rot_exp(w), right_jacobian(w), self.R @ skew(a)
        A, B, C = np.eye(9), np.zeros((9, 3)), np.zeros((9, 3))
        A[:3, :3], A[3:6, :3], A[6:, :3], A[6:, 3:6] = dR.T, -Ra * dt, -Ra * dt * dt / 2, np.eye(3) * dt
        B[:3] = Jr * dt
        C[3:6], C[6:] = self.R * dt, self.R * dt * dt / 2
        self.cov = A @ self.cov @ A.T + (self.sg ** 2 * B @ B.T + self.sa ** 2 * C @ C.T) / dt    # densities -> samples
        self.J = A @ self.J - np.hstack([B, C])                 # a bias enters exactly like the noise, with a minus
        self.p = self.p + self.v * dt + self.R @ a * dt * dt / 2
        self.v = self.v + self.R @ a * dt
        self.R, self.T = self.R @ dR, self.T + dt

    def corrected(self, bg, ba):
        """The same integral for other biases, to first order, without touching the samples again."""
        d = self.J @ np.concatenate([bg - self.bg, ba - self.ba])
        return self.R @ rot_exp(d[:3]), self.v + d[3:6], self.p + d[6:]

    def predict(self, R, v, p, g=np.array([0, 0, -9.81])):
        """State at the second key frame."""
        return R @ self.R, v + g * self.T + R @ self.v, p + v * self.T + g * self.T ** 2 / 2 + R @ self.p
# --8<-- [end:preint]


def imu_samples(rng=None, seconds=1.0, rate=200, sigma_g=1e-3, sigma_a=1e-2):
    """Gyro and accelerometer of a hand-held turn; noise only if rng is given."""
    dt = 1 / rate
    t = (np.arange(int(seconds * rate)) + 0.5) * dt
    gyro = np.stack([0.6 * np.sin(4 * t), 0.4 * np.cos(3 * t), 0.8 + 0.3 * np.sin(5 * t)], axis=1)
    acc = np.stack([1.5 * np.sin(6 * t), 0.8 * np.cos(4 * t), 9.81 + 0.5 * np.sin(7 * t)], axis=1)
    if rng is not None:
        gyro = gyro + rng.normal(0, sigma_g / math.sqrt(dt), gyro.shape)
        acc = acc + rng.normal(0, sigma_a / math.sqrt(dt), acc.shape)
    return gyro, acc, dt


def preintegrate(samples, bg, ba, **kw):
    pre = Preintegrated(bg, ba, **kw)
    for g, a in zip(*samples[:2]):
        pre.add(g, a, samples[2])
    return pre


def show_imu():
    s = imu_samples()
    zero = np.zeros(3)
    pre = preintegrate(s, zero, zero)
    print("14.6 preintegration of 200 samples (1 s)")
    print(f"  rotation {math.degrees(np.linalg.norm(rot_log(pre.R))):.2f} deg, dv {np.round(pre.v, 3).tolist()}, dp {np.round(pre.p, 3).tolist()}")
    unit = np.array([1, -1, 1]) / math.sqrt(3)
    for bg, ba in ((0.001, 0.01), (0.01, 0.1), (0.05, 0.5)):
        exact = preintegrate(s, bg * unit, ba * unit)
        R, v, p = pre.corrected(bg * unit, ba * unit)
        print(f"  bias change {bg} rad/s, {ba} m/s^2: position error {1e3 * np.linalg.norm(pre.p - exact.p):8.3f} mm ignored, "
              f"{1e3 * np.linalg.norm(p - exact.p):7.4f} mm with the Jacobian; rotation {math.degrees(np.linalg.norm(rot_log(exact.R.T @ pre.R))):.4f} "
              f"and {math.degrees(np.linalg.norm(rot_log(exact.R.T @ R))):.5f} deg")
    nees = []
    for seed in range(400):
        m = preintegrate(imu_samples(np.random.default_rng(seed)), zero, zero)
        e = np.concatenate([rot_log(pre.R.T @ m.R), m.v - pre.v, m.p - pre.p])
        nees.append(e @ np.linalg.solve(pre.cov, e))
    print(f"  400 noisy runs: mean of e^T cov^-1 e = {np.mean(nees):.2f} (9 unknowns: 9)")
    d = np.sqrt(np.diag(pre.cov))
    print(f"  std after 1 s: rotation {math.degrees(d[:3].max()):.3f} deg, velocity {1e3 * d[3:6].max():.1f} mm/s, position {1e3 * d[6:].max():.1f} mm")


SECTIONS = dict(tsdf=show_tsdf, rl=show_rl, cbs=show_cbs, orca=show_orca, cbf=show_cbf, ilqr=show_ilqr, slam=show_slam,
                vision=show_vision, imu=show_imu)

if __name__ == "__main__":
    for section in sys.argv[1:] or SECTIONS:
        SECTIONS[section]()
