#!/usr/bin/env python3
"""Chapters 15 and 16: costmap, graph search, sampling planners and path tracking for a differential-drive robot.

Run from the repo root to print every number used in the chapter (about 60 s):
    python3 docs/scripts/planning_control.py
    python3 docs/scripts/planning_control.py hybrid track   # one section: cost graph replan hybrid sampling
                                                            #              theory pursuit track local
Main demos: A* against Hybrid A*, and Pure Pursuit against Regulated Pure Pursuit.
Units are SI (m, rad, s). Grid cells are (row j, column i); poses are (x, y, yaw) in `map`.
Requires numpy.
"""
import heapq
import math
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from amcl_localization import Field, wrap  # noqa: E402

SQRT2 = math.sqrt(2.0)
LETHAL, INSCRIBED = 254, 253             # nav2_costmap_2d/cost_values.hpp
RES = 0.05                               # [m] cell size, repo A nav2_params.yaml:178

# Footprint of repo A (nav2_params.yaml:179-180), padded by 0.01 m, counter-clockwise from front left.
FOOTPRINT = np.array([[0.255, 0.13], [-0.075, 0.13], [-0.075, -0.13], [0.255, -0.13]])


# --8<-- [start:inflation]
def footprint_radii(poly):
    """Inscribed radius (origin to nearest edge) and circumscribed radius (origin to farthest corner)."""
    a, b = poly, np.roll(poly, -1, axis=0)
    t = np.clip(-(a * (b - a)).sum(1) / ((b - a) ** 2).sum(1), 0, 1)
    return np.linalg.norm(a + t[:, None] * (b - a), axis=1).min(), np.linalg.norm(poly, axis=1).max()


def inflate(occupied, res, inscribed, radius, scaling):
    """Costs of the Nav2 inflation layer. Returns (cost, distance to the nearest occupied cell [m])."""
    dist = Field(occupied, res, (0.0, 0.0), d_max=1e9).dist
    cost = np.floor((INSCRIBED - 1) * np.exp(-scaling * (dist - inscribed)))
    cost[dist > math.ceil(radius / res) * res + 1e-9] = 0       # Nav2 rounds the radius up to whole cells
    cost[dist <= inscribed] = INSCRIBED
    cost[occupied] = LETHAL
    return cost, dist
# --8<-- [end:inflation]


# --8<-- [start:aging]
def voxel_lifetime(decay, accel=0.0, model="linear", in_view=True, dt=0.2, t_max=3600.0):
    """Seconds until spatio_temporal_voxel_layer (Humble) forgets a voxel that is no longer measured."""
    age, t = 0.0, 0.0                                           # age = now - time of the mark
    while t < t_max:
        t += dt
        age += dt
        left = decay - age if model == "linear" else decay * math.exp(-age)
        jump = accel * age ** 3 / 6 if in_view else 0.0         # voxels inside the frustum age faster
        if left - jump < 0:
            return t
        age += jump                                             # the layer moves the mark back in time
    return math.inf
# --8<-- [end:aging]


# --8<-- [start:astar]
MOVES = [(dj, di, math.hypot(dj, di)) for dj in (-1, 0, 1) for di in (-1, 0, 1) if dj or di]


def octile(a, b):
    """Length of the shortest 8-connected path on an empty grid [cells]."""
    dj, di = abs(a[0] - b[0]), abs(a[1] - b[1])
    return max(dj, di) + (SQRT2 - 1) * min(dj, di)


def backtrack(parent, node):
    path = []
    while node is not None:
        path.append(node)
        node = parent[node]
    return path[::-1]


def grid_search(cost, start, goal, weight=1.0, h=octile, penalty=2.0):
    """weight 0: Dijkstra, 1: A*, > 1: Weighted A*. Returns path, its cost [cells], cells expanded."""
    ny, nx = cost.shape
    g, parent, closed = {start: 0.0}, {start: None}, set()
    heap = [(weight * h(start, goal), start)]
    while heap:
        _, u = heapq.heappop(heap)
        if u in closed:
            continue                                            # stale entry
        closed.add(u)
        if u == goal:
            return backtrack(parent, goal), g[goal], len(closed)
        for dj, di, d in MOVES:
            v = (u[0] + dj, u[1] + di)
            if not (0 <= v[0] < ny and 0 <= v[1] < nx) or cost[v] >= INSCRIBED or v in closed:
                continue
            new = g[u] + d * (1.0 + penalty * cost[v] / (INSCRIBED - 1))
            if new < g.get(v, math.inf):
                g[v], parent[v] = new, u
                heapq.heappush(heap, (new + weight * h(v, goal), v))
    return None, math.inf, len(closed)
# --8<-- [end:astar]


# --8<-- [start:theta]
def line_free(blocked, a, b):
    """True if no blocked cell is met on the segment between two cell centres, sampled every half cell."""
    n = 2 * max(abs(a[0] - b[0]), abs(a[1] - b[1])) + 1
    j = np.rint(np.linspace(a[0], b[0], n)).astype(int)
    i = np.rint(np.linspace(a[1], b[1], n)).astype(int)
    return not blocked[j, i].any()


def theta_star(blocked, start, goal):
    """Any-angle path by length only. A cell may take its grandparent as parent."""
    def euclid(a, b):
        return math.hypot(a[0] - b[0], a[1] - b[1])

    ny, nx = blocked.shape
    g, parent, closed = {start: 0.0}, {start: None}, set()
    heap = [(euclid(start, goal), start)]
    while heap:
        _, u = heapq.heappop(heap)
        if u in closed:
            continue
        closed.add(u)
        if u == goal:
            return backtrack(parent, goal), g[goal], len(closed)
        for dj, di, _ in MOVES:
            v = (u[0] + dj, u[1] + di)
            if not (0 <= v[0] < ny and 0 <= v[1] < nx) or blocked[v] or v in closed:
                continue
            p = parent[u] if parent[u] is not None and line_free(blocked, parent[u], v) else u
            new = g[p] + euclid(p, v)
            if new < g.get(v, math.inf):
                g[v], parent[v] = new, p
                heapq.heappush(heap, (new + euclid(v, goal), v))
    return None, math.inf, len(closed)
# --8<-- [end:theta]


# --8<-- [start:dstar]
class DStarLite:
    """Replanning after map changes. Searches from the goal, so g stays valid while the robot moves."""

    def __init__(self, blocked, start, goal):
        self.blocked, self.start, self.last, self.goal = blocked.copy(), start, start, goal
        self.g, self.rhs, self.km, self.heap, self.entry = {}, {goal: 0.0}, 0.0, [], {}
        self.expanded = 0
        self.push(goal)

    def key(self, s):
        m = min(self.g.get(s, math.inf), self.rhs.get(s, math.inf))
        return round(m + octile(self.start, s) + self.km, 6), round(m, 6)      # rounding: float ties must stay ties

    def push(self, s):
        self.entry[s] = self.key(s)
        heapq.heappush(self.heap, (self.entry[s], s))

    def neighbors(self, u):
        ny, nx = self.blocked.shape
        for dj, di, d in MOVES:
            v = (u[0] + dj, u[1] + di)
            if 0 <= v[0] < ny and 0 <= v[1] < nx:
                yield v, math.inf if self.blocked[u] or self.blocked[v] else d

    def update(self, u):
        if u != self.goal:
            self.rhs[u] = min(c + self.g.get(v, math.inf) for v, c in self.neighbors(u))
        self.entry.pop(u, None)
        if self.g.get(u, math.inf) != self.rhs.get(u, math.inf):    # inconsistent: must be in the queue
            self.push(u)

    def plan(self):
        """Repair g until the start is consistent, then walk downhill. Returns (path, cost)."""
        while self.heap:
            k, u = self.heap[0]
            if self.entry.get(u) != k:                              # stale entry
                heapq.heappop(self.heap)
                continue
            g, rhs = self.g.get(self.start, math.inf), self.rhs.get(self.start, math.inf)
            if k >= self.key(self.start) and g == rhs:
                break
            heapq.heappop(self.heap)
            del self.entry[u]
            self.expanded += 1
            if k < self.key(u):
                self.push(u)                                        # the key grew since it was queued
            elif self.g.get(u, math.inf) > self.rhs[u]:
                self.g[u] = self.rhs[u]
                for v, _ in self.neighbors(u):
                    self.update(v)
            else:
                self.g[u] = math.inf
                for v in [u] + [v for v, _ in self.neighbors(u)]:
                    self.update(v)
        path, u = [self.start], self.start
        if self.g.get(u, math.inf) == math.inf:
            return None, math.inf
        while u != self.goal:
            u = min(self.neighbors(u), key=lambda vc: vc[1] + self.g.get(vc[0], math.inf))[0]
            path.append(u)
        return path, self.g[self.start]

    def move_and_change(self, start, changed):
        """The robot now stands at `start`; `changed` maps cells to their new blocked flag."""
        self.start = start
        self.km += octile(self.last, start)
        self.last = start
        for cell, flag in changed.items():
            self.blocked[cell] = flag
        for cell in changed:
            for v in [cell] + [v for v, _ in self.neighbors(cell)]:
                self.update(v)
# --8<-- [end:dstar]


# --8<-- [start:dubins]
def dubins(a, b, radius):
    """Shortest forward-only path between poses. Returns (length, word, (t, p, q)) in units of radius."""
    def mod(x):
        return x % (2 * math.pi)

    dx, dy = (b[0] - a[0]) / radius, (b[1] - a[1]) / radius
    d, th = math.hypot(dx, dy), math.atan2(dy, dx)
    al, be = mod(a[2] - th), mod(b[2] - th)
    sa, sb, ca, cb, cab = math.sin(al), math.sin(be), math.cos(al), math.cos(be), math.cos(al - be)
    out = []
    p2 = 2 + d * d - 2 * cab + 2 * d * (sa - sb)
    if p2 >= 0:
        f = math.atan2(cb - ca, d + sa - sb)
        out.append(("LSL", mod(f - al), math.sqrt(p2), mod(be - f)))
    p2 = 2 + d * d - 2 * cab + 2 * d * (sb - sa)
    if p2 >= 0:
        f = math.atan2(ca - cb, d - sa + sb)
        out.append(("RSR", mod(al - f), math.sqrt(p2), mod(f - be)))
    p2 = d * d - 2 + 2 * cab + 2 * d * (sa + sb)
    if p2 >= 0:
        p = math.sqrt(p2)
        f = math.atan2(-ca - cb, d + sa + sb) - math.atan2(-2.0, p)
        out.append(("LSR", mod(f - al), p, mod(f - be)))
    p2 = d * d - 2 + 2 * cab - 2 * d * (sa + sb)
    if p2 >= 0:
        p = math.sqrt(p2)
        f = math.atan2(ca + cb, d - sa - sb) - math.atan2(2.0, p)
        out.append(("RSL", mod(al - f), p, mod(be - f)))
    c = (6 - d * d + 2 * cab + 2 * d * (sa - sb)) / 8
    if abs(c) <= 1:
        p = mod(2 * math.pi - math.acos(c))
        t = mod(al - math.atan2(ca - cb, d - sa + sb) + p / 2)
        out.append(("RLR", t, p, mod(al - be - t + p)))
    c = (6 - d * d + 2 * cab + 2 * d * (sb - sa)) / 8
    if abs(c) <= 1:
        p = mod(2 * math.pi - math.acos(c))
        t = mod(-al + math.atan2(-ca + cb, d + sa - sb) + p / 2)
        out.append(("LRL", t, p, mod(be - al - t + p)))
    word, *tpq = min(out, key=lambda w: w[1] + w[2] + w[3])
    return radius * sum(tpq), word, tpq


def arc(pose, kappa, s):
    """Pose after travelling s metres along a circle of signed curvature kappa. s may be an array."""
    x, y, th = pose
    if abs(kappa) < 1e-9:
        return np.stack([x + s * np.cos(th), y + s * np.sin(th), th + 0.0 * s], axis=-1)
    t2 = th + kappa * s
    return np.stack([x + (np.sin(t2) - math.sin(th)) / kappa, y - (np.cos(t2) - math.cos(th)) / kappa, t2], axis=-1)


def dubins_path(a, b, radius, step=0.02):
    length, word, tpq = dubins(a, b, radius)
    out, pose = [np.array([a])], np.asarray(a, float)
    for letter, amount in zip(word, tpq):
        s = amount * radius
        kappa = {"L": 1 / radius, "R": -1 / radius, "S": 0.0}[letter]
        pts = arc(pose, kappa, np.linspace(0, s, max(2, int(s / step) + 2))[1:])
        out.append(pts)
        pose = pts[-1]
    return length, np.vstack(out)
# --8<-- [end:dubins]


# --8<-- [start:hybrid]
class FootprintChecker:
    """Collision test of the real polygon: samples of its outline against the occupied cells."""

    def __init__(self, occupied, res, poly=FOOTPRINT, dist=None):
        a, b = poly, np.roll(poly, -1, axis=0)
        self.outline = np.vstack([p + np.linspace(0, 1, 1 + int(np.linalg.norm(q - p) / (res / 2)))[:, None] * (q - p)
                                  for p, q in zip(a, b)])
        self.occupied, self.res = np.pad(occupied, 1, constant_values=True), res
        self.dist, self.reach = dist, footprint_radii(poly)[1] + 1.5 * res       # beyond this no edge can touch

    def arc_free(self, seg, cell):
        """A short arc that ends in `cell`: skip the polygon test when every obstacle is far away."""
        far = self.dist is not None and self.dist[cell] > self.reach + abs(seg[-1] - seg[0])[:2].max()
        return far or self.free(seg).all()

    def free(self, poses):
        """One bool per pose (n, 3)."""
        poses = np.atleast_2d(poses)
        c, s = np.cos(poses[:, 2])[:, None], np.sin(poses[:, 2])[:, None]
        x = poses[:, :1] + c * self.outline[:, 0] - s * self.outline[:, 1]
        y = poses[:, 1:2] + s * self.outline[:, 0] + c * self.outline[:, 1]
        ny, nx = self.occupied.shape
        j = (np.floor(y / self.res).astype(int) + 1).clip(0, ny - 1)
        i = (np.floor(x / self.res).astype(int) + 1).clip(0, nx - 1)
        return ~self.occupied[j, i].any(axis=1)


def cost_to_goal(cost, goal, penalty):
    """Dijkstra from the goal over the whole grid [cells]: the obstacle heuristic of Hybrid A*."""
    ny, nx = cost.shape
    factor = np.where(cost >= INSCRIBED, np.inf, 1.0 + penalty * cost / (INSCRIBED - 1))
    d = np.full((ny, nx), np.inf)
    d[goal] = 0.0
    heap = [(0.0, goal)]
    while heap:
        g, (j, i) = heapq.heappop(heap)
        if g > d[j, i]:
            continue
        for dj, di, c in MOVES:
            v = (j + dj, i + di)
            if 0 <= v[0] < ny and 0 <= v[1] < nx and g + c * factor[j, i] < d[v]:
                d[v] = g + c * factor[j, i]                     # a forward move pays for the cell it enters
                if factor[v] < np.inf:
                    heapq.heappush(heap, (d[v], v))
    return d


def hybrid_astar(cost, checker, start, goal, radius, res=RES, bins=72, penalty=2.0, turn=1.2, shot_every=3.5,
                 h_mode="both", shot_max=3.0):
    """Forward-only Hybrid A*. Returns poses (n, 3), cost [m], nodes expanded, share of the path from the shot."""
    bin_size = 2 * math.pi / bins
    steps = max(1, math.ceil(2 * math.asin(min(1.0, SQRT2 * res / (2 * radius))) / bin_size))
    s = radius * steps * bin_size                               # arc length: leaves the cell and hits a bin
    samples = np.linspace(0, s, max(2, int(s / (res / 2)) + 1))[1:]
    goal_cell = (int(goal[1] / res), int(goal[0] / res))
    # an 8-connected path is up to 1 / cos(22.5 deg) longer than the free one: scale it back to a lower bound
    grid_h = cost_to_goal(cost, goal_cell, penalty) * res * math.cos(math.pi / 8)

    def cell(p):
        return int(p[1] / res), int(p[0] / res)

    def key(p):
        return (*cell(p), int(round(p[2] / bin_size)) % bins)

    def heuristic(p):
        h1 = grid_h[cell(p)] if h_mode != "dubins" else 0.0
        h2 = dubins(p, goal, radius)[0] if h_mode != "grid" else 0.0
        return max(h1, h2)

    start = tuple(start)
    g, parent = {key(start): 0.0}, {key(start): (None, None)}
    heap, closed, until_shot = [(heuristic(start), key(start), start)], set(), 0
    while heap:
        _, k, p = heapq.heappop(heap)
        if k in closed:
            continue
        closed.add(k)
        until_shot -= 1
        if until_shot <= 0 and grid_h[cell(p)] < shot_max:      # analytic expansion: try to finish exactly
            until_shot = max(1, int(grid_h[cell(p)] / s / shot_every))
            length, tail = dubins_path(p, goal, radius)
            if checker.free(tail).all():
                pieces, node = [tail], k
                while parent[node][0] is not None:
                    node, seg = parent[node]
                    pieces.append(seg)
                path = np.vstack([[start]] + pieces[::-1])
                return path, g[k] + length, len(closed), length
        for kappa in (0.0, 1 / radius, -1 / radius):
            seg = arc(p, kappa, samples)
            q = (seg[-1][0], seg[-1][1], float(wrap(seg[-1][2])))
            if not (0 <= q[0] < cost.shape[1] * res and 0 <= q[1] < cost.shape[0] * res):
                continue
            kq, c = key(q), cost[cell(q)]
            if kq in closed or c >= INSCRIBED or not checker.arc_free(seg, cell(q)):
                continue
            new = g[k] + s * (1 + penalty * c / (INSCRIBED - 1)) * (turn if kappa else 1.0)
            if new < g.get(kq, math.inf):
                g[kq], parent[kq] = new, (k, seg)
                heapq.heappush(heap, (new + heuristic(q), kq, q))
    return None, math.inf, len(closed), 0.0
# --8<-- [end:hybrid]


# --8<-- [start:rrt]
class World:
    """Axis-aligned boxes (x0, y0, x1, y1) inside `size`; a point robot."""

    def __init__(self, size, boxes):
        self.size, self.boxes = np.asarray(size, float), np.asarray(boxes, float).reshape(-1, 4)

    def free(self, a, b):
        """Exact segment test: the segment meets a box if its x and y intervals of t overlap in [0, 1]."""
        d = np.where(b - a == 0, 1e-12, b - a)
        t1, t2 = (self.boxes[:, :2] - a) / d, (self.boxes[:, 2:] - a) / d
        lo, hi = np.minimum(t1, t2).max(axis=1), np.maximum(t1, t2).min(axis=1)
        return not (np.maximum(lo, 0) < np.minimum(hi, 1)).any()


def sample_informed(rng, start, goal, c_best):
    """Uniform sample in the ellipse of points x with |x - start| + |x - goal| <= c_best."""
    c_min = np.linalg.norm(goal - start)
    r = math.sqrt(rng.random())
    ang = rng.uniform(0, 2 * math.pi)
    ball = np.array([r * math.cos(ang) * c_best / 2, r * math.sin(ang) * math.sqrt(c_best ** 2 - c_min ** 2) / 2])
    u = (goal - start) / c_min
    return (start + goal) / 2 + np.array([u * [1, -1] @ ball, u[::-1] @ ball])


def rrt(world, start, goal, n, step=0.3, star=True, informed=False, bias=0.05, seed=0, gamma=None):
    """RRT (star=False), RRT* or Informed RRT*. Returns best cost after each sample and the best path."""
    rng = np.random.default_rng(seed)
    start, goal = np.asarray(start, float), np.asarray(goal, float)
    if gamma is None:                                           # 2 (1 + 1/d)^(1/d) (area / pi)^(1/d), d = 2
        gamma = 1.1 * 2 * math.sqrt(1.5) * math.sqrt(world.size.prod() / math.pi)
    x, cost, parent, children = np.empty((n + 1, 2)), np.full(n + 1, np.inf), [-1] * (n + 1), [[] for _ in range(n + 1)]
    x[0], cost[0], m, best, goals, history = start, 0.0, 1, math.inf, [], []

    def total():
        return min((cost[i] + np.linalg.norm(x[i] - goal) for i in goals), default=math.inf)

    for _ in range(n):
        if informed and best < math.inf:
            z = sample_informed(rng, start, goal, best)
            while (z < 0).any() or (z > world.size).any():      # the ellipse may stick out of the map
                z = sample_informed(rng, start, goal, best)
        else:
            z = goal if rng.random() < bias else rng.random(2) * world.size
        d = np.linalg.norm(x[:m] - z, axis=1)
        near = int(d.argmin())
        new = z if d[near] <= step else x[near] + step * (z - x[near]) / d[near]
        if (new >= 0).all() and (new <= world.size).all() and world.free(x[near], new):
            x[m] = new
            parent[m], cost[m] = near, cost[near] + np.linalg.norm(new - x[near])
            if star:
                d = np.linalg.norm(x[:m] - new, axis=1)
                ball = np.flatnonzero(d <= min(step, gamma * math.sqrt(math.log(m + 1) / (m + 1))))
                for i in ball:                                  # cheapest parent
                    if cost[i] + d[i] < cost[m] and world.free(x[i], new):
                        parent[m], cost[m] = int(i), cost[i] + d[i]
                for i in ball:                                  # rewire the neighbours through the new node
                    if cost[m] + d[i] < cost[i] - 1e-12 and world.free(new, x[i]):
                        children[parent[i]].remove(i)
                        parent[i] = m
                        children[m].append(i)
                        gain, stack = cost[i] - cost[m] - d[i], [i]
                        while stack:                            # the whole subtree gets cheaper
                            k = stack.pop()
                            cost[k] -= gain
                            stack.extend(children[k])
            children[parent[m]].append(m)
            if np.linalg.norm(new - goal) <= step and world.free(new, goal):
                goals.append(m)
            m += 1
        best = total()
        history.append(best)
    if best == math.inf:
        return np.array(history), None
    node, path = min(goals, key=lambda i: cost[i] + np.linalg.norm(x[i] - goal)), [goal]
    while node != -1:
        path.append(x[node])
        node = parent[node]
    return np.array(history), np.array(path[::-1])


def rrt_connect(world, start, goal, n=5000, step=0.3, seed=0):
    """Two greedy trees. Returns (path, samples used)."""
    rng = np.random.default_rng(seed)
    trees = [([np.asarray(p, float)], [-1]) for p in (start, goal)]

    def extend(tree, z):
        pts, par = tree
        d = np.linalg.norm(np.array(pts) - z, axis=1)
        k = int(d.argmin())
        new = z if d[k] <= step else pts[k] + step * (z - pts[k]) / d[k]
        if not world.free(pts[k], new):
            return None
        pts.append(new)
        par.append(k)
        return new

    for i in range(n):
        a, b = trees[i % 2], trees[1 - i % 2]
        new = extend(a, rng.random(2) * world.size)
        if new is None:
            continue
        q = extend(b, new)
        while q is not None and not np.array_equal(q, new):     # connect: keep going until blocked
            q = extend(b, new)
        if q is not None:
            half = []
            for pts, par in trees:
                k, side = len(pts) - 1, []
                while k != -1:
                    side.append(pts[k])
                    k = par[k]
                half.append(side)
            return np.array(half[0][::-1] + half[1][1:]), i + 1
    return None, n


def shortcut(world, path, tries=200, seed=0):
    """Replace random sub-paths by straight segments when they are free."""
    rng, path = np.random.default_rng(seed), [np.asarray(p, float) for p in densify(np.asarray(path), 0.1)]
    for _ in range(tries):
        if len(path) < 3:
            break
        i, j = sorted(rng.choice(len(path), 2, replace=False))
        if j > i + 1 and world.free(path[i], path[j]):
            path = path[:i + 1] + path[j:]
    return np.array(path)
# --8<-- [end:rrt]


# --8<-- [start:rrttheory]
def ball_volume(d):
    return math.pi ** (d / 2) / math.gamma(d / 2 + 1)


def completeness_samples(length, clearance, step, volume, d=2, fail=0.01):
    """Samples after which the proof guarantees a path with probability 1 - fail: (balls m, hit rate p, n)."""
    nu = min(clearance, step)
    m, p = math.ceil(5 * length / nu), ball_volume(d) * (nu / 5) ** d / volume
    lo, hi = m / p, 10 * m / p
    while hi - lo > 1:                                          # P(Poisson(n p) < m) <= fail
        n = (lo + hi) / 2
        k = np.arange(m)
        logs = k * math.log(n * p) - n * p - np.array([math.lgamma(i + 1) for i in k])
        lo, hi = (n, hi) if np.exp(logs).sum() > fail else (lo, n)
    return m, p, math.ceil(hi)


def rrt_star_neighbours(n, d):
    """Expected number of samples inside the smallest admissible radius: 2^d (1 + 1/d) log n."""
    return 2 ** d * (1 + 1 / d) * math.log(n)


def informed_volume(c_best, c_min, d):
    """Volume of the points x with |x - start| + |x - goal| <= c_best in d dimensions."""
    return ball_volume(d) * c_best / 2 * (math.sqrt(c_best ** 2 - c_min ** 2) / 2) ** (d - 1)
# --8<-- [end:rrttheory]


def path_length(path):
    p = np.asarray(path, float)[:, :2]
    return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum())


def visibility_optimum(world, start, goal, eps=1e-7):
    """True shortest path for a point robot: Dijkstra over the box corners."""
    b = world.boxes + np.array([-eps, -eps, eps, eps])
    pts = [np.asarray(start, float), np.asarray(goal, float)]
    pts += [np.array([x, y]) for x0, y0, x1, y1 in b for x in (x0, x1) for y in (y0, y1)
            if 0 < x < world.size[0] and 0 < y < world.size[1]]
    n = len(pts)
    w = np.array([[np.linalg.norm(p - q) if world.free(p, q) else np.inf for q in pts] for p in pts])
    d, done = np.full(n, np.inf), np.zeros(n, bool)
    d[0] = 0
    for _ in range(n):
        u = int(np.where(done, np.inf, d).argmin())
        done[u] = True
        d = np.minimum(d, d[u] + w[u])
    return float(d[1])


# --8<-- [start:pursuit]
def body_frame(pose, points):
    """Points (n, 2) of the world expressed in the robot frame."""
    d = np.asarray(points, float)[..., :2] - np.asarray(pose[:2])
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.stack([c * d[..., 0] + s * d[..., 1], -s * d[..., 0] + c * d[..., 1]], axis=-1)


def carrot(local, lookahead):
    """Exact intersection of the path (robot frame, already pruned) with the circle of radius lookahead."""
    r = np.linalg.norm(local, axis=1)
    k = int(np.argmax(r >= lookahead))
    if r[k] < lookahead:
        return local[-1]                                        # near the goal: aim at the last point
    if k == 0:
        return local[0]
    a, d = local[k - 1], local[k] - local[k - 1]
    qa, qb, qc = d @ d, a @ d, a @ a - lookahead ** 2           # |a + t d|^2 = L^2, a inside, a + d outside
    return a + d * (-qb + math.sqrt(qb * qb - qa * qc)) / qa


def pure_pursuit(local, v, cfg):
    """Fixed lookahead, fixed speed."""
    p = carrot(local, cfg["lookahead"])
    return cfg["v_max"], cfg["v_max"] * 2 * p[1] / max(p @ p, 1e-3)


def regulated_pure_pursuit(local, v, cfg, cost=0.0):
    """Velocity rules of nav2_regulated_pure_pursuit_controller 1.1.x (Humble)."""
    p = carrot(local, min(max(abs(v) * cfg["lookahead_time"], cfg["l_min"]), cfg["l_max"]))
    kappa = 2 * p[1] / max(p @ p, 1e-3)
    v_curv = v_cost = cfg["v_max"]
    if abs(kappa) * cfg["r_min"] > 1.0:                         # tighter than r_min: v proportional to radius
        v_curv *= 1.0 / (abs(kappa) * cfg["r_min"])
    if cfg.get("cost_scaling") and 0 < cost < 255:              # invert the inflation formula to a distance
        dist = -math.log(cost / (INSCRIBED - 1)) / cfg["inflation_scaling"] + cfg["inscribed"]
        if dist < cfg["cost_dist"]:
            v_cost *= cfg["cost_gain"] * dist / cfg["cost_dist"]
    speed = max(min(v_curv, v_cost), cfg["v_reg_min"])
    if path_length(local) < cfg["approach_dist"]:               # slow down near the goal
        speed = min(speed, max(speed * np.linalg.norm(local[-1]) / cfg["approach_dist"], cfg["v_approach"]))
    return speed, speed * kappa
# --8<-- [end:pursuit]


# repo A: nav2_params.yaml:139-162 (controller) and :309-322 (velocity_smoother)
RPP_A = dict(v_max=0.20, lookahead=0.4, l_min=0.25, l_max=0.7, lookahead_time=1.5, r_min=0.9, v_reg_min=0.10,
             approach_dist=0.4, v_approach=0.05)
SMOOTHER_A = dict(v=0.30, w=0.4, av=0.8, aw=2.0, dv=1.0, dw=2.5)


def smoother_step(prev, cmd, dt, lim):
    """Per-axis limits of nav2_velocity_smoother with scale_velocities false: axes are clipped separately."""
    out = []
    for p, c, m, a, d in zip(prev, cmd, (lim["v"], lim["w"]), (lim["av"], lim["aw"]), (lim["dv"], lim["dw"])):
        c = min(max(c, -m), m)
        speeding_up = abs(c) >= abs(p) and c * p >= 0
        room = (a if speeding_up else d) * dt
        out.append(min(max(c, p - room), p + room))
    return tuple(out)


# --8<-- [start:track]
def track(path, controller, cfg, pose, limits=SMOOTHER_A, dt_control=0.1, dt=0.01, lag=0.1, t_max=120.0,
          goal_tol=0.15):
    """Closed loop: controller at 10 Hz -> velocity limits -> first-order base with time constant `lag`."""
    path, pose = np.asarray(path, float)[:, :2], np.asarray(pose, float).copy()
    twist, cmd, log, k = np.zeros(2), (0.0, 0.0), [], 0
    seg = np.diff(path, axis=0)
    seg_len2 = np.maximum((seg ** 2).sum(1), 1e-12)
    for n in range(int(t_max / dt)):
        if n % round(dt_control / dt) == 0:
            ahead = path[k:]                                    # never look back behind the last nearest point
            window = max(2, int(np.searchsorted(np.cumsum(np.r_[0, np.sqrt(seg_len2[k:])]), 1.0)))
            k += int(np.linalg.norm(ahead[:window] - pose[:2], axis=1).argmin())
            want = controller(body_frame(pose, path[k:]), twist[0], cfg)
            cmd = smoother_step(cmd, want, dt_control, limits)
        twist += (np.asarray(cmd) - twist) * dt / lag
        pose += dt * np.array([twist[0] * math.cos(pose[2]), twist[0] * math.sin(pose[2]), twist[1]])
        t = np.clip(((pose[:2] - path[:-1]) * seg).sum(1) / seg_len2, 0, 1)
        off = np.linalg.norm(path[:-1] + t[:, None] * seg - pose[:2], axis=1).min()
        log.append((*pose, *twist, off, want[1]))
        if np.linalg.norm(pose[:2] - path[-1]) < goal_tol and k > len(path) // 2:
            break
    return np.array(log), n * dt
# --8<-- [end:track]


# --8<-- [start:dwa]
def rollout(pose, v, w, dt, steps):
    """Constant (v, w) arcs from one pose. v, w: (n,). Returns (n, steps, 3)."""
    t = dt * np.arange(1, steps + 1)
    th = pose[2] + w[:, None] * t
    k = np.where(np.abs(w) < 1e-6, 1e-6, w)[:, None]
    x = pose[0] + v[:, None] / k * (np.sin(pose[2] + k * t) - math.sin(pose[2]))
    y = pose[1] - v[:, None] / k * (np.cos(pose[2] + k * t) - math.cos(pose[2]))
    return np.stack([x, y, th], axis=-1)


def dwa(pose, twist, path, clearance, lim, dt_control=0.1, sim_time=1.7, nv=11, nw=21, robot=0.18,
        weights=(0.3, 1.0, 0.3)):
    """One Dynamic Window step: sample reachable (v, w), roll out, score. Returns (v, w) or None."""
    lo = np.maximum([0.0, -lim["w"]], np.array(twist) - np.array([lim["dv"], lim["dw"]]) * dt_control)
    hi = np.minimum([lim["v"], lim["w"]], np.array(twist) + np.array([lim["av"], lim["aw"]]) * dt_control)
    v, w = (a.ravel() for a in np.meshgrid(np.linspace(lo[0], hi[0], nv), np.linspace(lo[1], hi[1], nw)))
    traj = rollout(pose, v, w, 0.1, int(sim_time / 0.1))
    d = clearance(traj[..., 0], traj[..., 1]).min(axis=1)
    ok = (d > robot) & (v ** 2 <= 2 * lim["dv"] * np.maximum(d - robot, 0))      # can still stop in time
    if not ok.any():
        return None
    end = traj[:, -1]
    gap = np.linalg.norm(end[:, None, :2] - path[None, :, :2], axis=2)
    near = gap.argmin(axis=1)
    remaining = (len(path) - 1 - near) / len(path)
    a, b, c = weights
    score = a * gap.min(axis=1) + b * remaining * path_length(path) + c * np.clip(0.4 - d, 0, None) / 0.4
    best = int(np.where(ok, score, np.inf).argmin())
    return float(v[best]), float(w[best])
# --8<-- [end:dwa]


# --8<-- [start:mppi]
class Mppi:
    """One-iteration MPPI with the update of nav2_mppi_controller (Humble), differential drive."""

    def __init__(self, lim, steps=28, batch=1000, dt=0.1, temperature=0.3, gamma=0.015, std=(0.2, 0.4),
                 w_path=4.0, w_progress=15.0, seed=0):
        self.lim, self.dt, self.temperature, self.gamma = lim, dt, temperature, gamma
        self.std, self.batch, self.rng = np.array(std), batch, np.random.default_rng(seed)
        self.w_path, self.w_progress = w_path, w_progress
        self.u = np.zeros((steps, 2))                           # nominal controls (v, w)

    def __call__(self, pose, twist, path, clearance, robot=0.18):
        hi = np.array([self.lim["v"], self.lim["w"]])
        c = self.u + self.rng.normal(size=(self.batch, *self.u.shape)) * self.std     # sampled controls
        bounded = np.clip(c, [0.0, -hi[1]], hi)
        applied = np.empty_like(c)                              # what the base can really do
        prev = np.broadcast_to(twist, (self.batch, 2))
        up = np.array([self.lim["av"], self.lim["aw"]]) * self.dt
        for t in range(c.shape[1]):
            prev = applied[:, t] = np.clip(bounded[:, t], prev - up, prev + up)
        th = pose[2] + np.cumsum(applied[..., 1], axis=1) * self.dt
        before = np.concatenate([np.full((self.batch, 1), pose[2]), th[:, :-1]], axis=1)
        x = pose[0] + np.cumsum(applied[..., 0] * np.cos(before), axis=1) * self.dt
        y = pose[1] + np.cumsum(applied[..., 0] * np.sin(before), axis=1) * self.dt
        d = clearance(x, y)
        gap = np.hypot(x[:, ::4, None] - path[:, 0], y[:, ::4, None] - path[:, 1])
        end = np.argmin(gap[:, -1], axis=1)
        cost = self.w_path * gap.min(axis=2).mean(axis=1)
        cost += self.w_progress * (len(path) - 1 - end) / len(path) * path_length(path)
        cost += 1000.0 * (d < robot).any(axis=1) + 4.0 * np.clip(0.4 - d, 0, None).mean(axis=1) / 0.4
        cost += self.gamma * ((self.u / self.std ** 2) * (c - self.u)).sum(axis=(1, 2))
        w = np.exp(-(cost - cost.min()) / self.temperature)
        w /= w.sum()
        self.u = np.einsum("k,kts->ts", w, c)                   # weighted average of all samples
        self.u = np.clip(self.u, [0.0, -hi[1]], hi)             # only the average is clipped: no bias from noise
        out = self.u[0].copy()
        self.u = np.vstack([self.u[1:], self.u[-1:]])           # warm start for the next call
        self.effective = 1.0 / (w ** 2).sum()
        return float(out[0]), float(out[1])
# --8<-- [end:mppi]


# --8<-- [start:softmin]
def linear_softmin(g, std, temperature):
    """MPPI update for a cost that is linear in the noise, S = g.e: exact mean shift and effective share."""
    g, std = np.asarray(g, float), np.asarray(std, float)
    return -std ** 2 * g / temperature, math.exp(-((std * g / temperature) ** 2).sum())
# --8<-- [end:softmin]


# --8<-- [start:teb]
def teb_residuals(z, start, goal, clearance, lim, robot):
    """Stacked weighted residuals of a band: n poses between start and goal, n + 1 time gaps."""
    n = (len(z) - 1) // 4
    poses = np.vstack([start, z[:3 * n].reshape(n, 3), goal])
    dt = z[3 * n:]
    d, yaw = np.diff(poses[:, :2], axis=0), poses[:, 2]
    dyaw = wrap(np.diff(yaw))
    # both poses lie on one circular arc: (cos0 + cos1, sin0 + sin1) x d = 0
    arc_err = (np.cos(yaw[:-1]) + np.cos(yaw[1:])) * d[:, 1] - (np.sin(yaw[:-1]) + np.sin(yaw[1:])) * d[:, 0]
    v = (d[:, 0] * np.cos(yaw[:-1]) + d[:, 1] * np.sin(yaw[:-1])) / dt
    w = dyaw / dt
    va = np.diff(np.r_[0, v, 0]) / np.r_[dt[0], (dt[1:] + dt[:-1]) / 2, dt[-1]]
    mid = np.vstack([poses[1:-1, :2], (poses[1:, :2] + poses[:-1, :2]) / 2])     # poses and midpoints
    return np.concatenate([1.0 * dt, 60.0 * arc_err,
                           20.0 * np.clip(np.abs(v) - lim["v"], 0, None), 20.0 * np.clip(-v, 0, None),
                           20.0 * np.clip(np.abs(w) - lim["w"], 0, None), 5.0 * np.clip(np.abs(va) - lim["av"], 0, None),
                           50.0 * np.clip(robot + 0.05 - clearance(mid[:, 0], mid[:, 1]), 0, None)])


def teb(start, goal, guess, clearance, lim, robot=0.18, iters=60):
    """Levenberg-Marquardt on the band. guess: (n, 3) inner poses. Returns poses, time gaps, cost."""
    pts = np.vstack([start, guess, goal])
    dt = np.maximum(np.linalg.norm(np.diff(pts[:, :2], axis=0), axis=1) / lim["v"], 0.05)
    z, mu = np.r_[guess.ravel(), dt], 1e-2

    def f(q):
        return teb_residuals(q, start, goal, clearance, lim, robot)

    r = f(z)
    for _ in range(iters):
        J = np.stack([(f(z + h) - r) / 1e-6 for h in 1e-6 * np.eye(len(z))], axis=1)
        H, b = J.T @ J, J.T @ r
        step = np.linalg.solve(H + mu * np.diag(np.diag(H) + 1e-6), -b)
        trial = z + step
        trial[3 * len(guess):] = np.maximum(trial[3 * len(guess):], 0.01)
        r_new = f(trial)
        if r_new @ r_new < r @ r:
            done = r @ r - r_new @ r_new < 1e-7
            z, r, mu = trial, r_new, max(mu / 3, 1e-9)
            if done:
                break
        else:
            mu *= 4
    n = len(guess)
    return np.vstack([start, z[:3 * n].reshape(n, 3), goal]), z[3 * n:], float(r @ r)
# --8<-- [end:teb]


# --8<-- [start:winding]
def swept_angle(path, point):
    """Signed angle [rad] through which the line of sight from `point` turns along the path."""
    d = np.asarray(path, float)[:, :2] - np.asarray(point, float)
    cross = d[:-1, 0] * d[1:, 1] - d[:-1, 1] * d[1:, 0]
    return float(np.arctan2(cross, (d[:-1] * d[1:]).sum(1)).sum())
# --8<-- [end:winding]


# ---------------------------------------------------------------- scenes and printed sections
def room():
    """6 x 4 m room with two walls that force an S-shaped route. Rows are y."""
    occ = np.zeros((80, 120), bool)
    occ[0], occ[-1], occ[:, 0], occ[:, -1] = True, True, True, True
    occ[:52, 48:50] = True                                      # wall from the bottom, x = 2.4 m
    occ[28:, 78:80] = True                                      # wall from the top, x = 3.9 m
    return occ


def cell_of(x, y, res=RES):
    return int(y / res), int(x / res)


def to_metres(path, res=RES):
    p = np.asarray(path, float)
    return np.stack([(p[:, 1] + 0.5) * res, (p[:, 0] + 0.5) * res], axis=1)


def with_heading(xy):
    d = np.diff(xy, axis=0)
    th = np.arctan2(d[:, 1], d[:, 0])
    return np.column_stack([xy, np.r_[th, th[-1]]])


def max_curvature(poses):
    """Largest heading change per metre between consecutive samples."""
    d = np.linalg.norm(np.diff(poses[:, :2], axis=0), axis=1)
    keep = d > 1e-6
    return float((np.abs(wrap(np.diff(poses[:, 2])))[keep] / d[keep]).max())


def show_cost():
    r_in, r_out = footprint_radii(FOOTPRINT)
    print(f"15.1 footprint of repo A: inscribed {r_in:.3f} m, circumscribed {r_out:.3f} m, half width 0.130 m")
    occ = np.zeros((41, 41), bool)
    occ[20, 20] = True
    print("  distance [m]          : " + " ".join(f"{d * RES:5.2f}" for d in range(0, 13)))
    for name, radius, k in (("repo A 0.13 / 10", 0.13, 10.0), ("0.45 / 10", 0.45, 10.0), ("0.45 / 4", 0.45, 4.0)):
        c, _ = inflate(occ, RES, r_in, radius, k)
        print(f"  {name:22s}: " + " ".join(f"{int(v):5d}" for v in c[20, 20:33]))
    print("  corridor width [m]: does the grid planner accept it, does the real footprint fit (robot parallel, centred)")
    for cells in range(3, 9):
        occ = np.ones((40, 60), bool)
        occ[20:20 + cells] = False
        cost, _ = inflate(occ, RES, r_in, 0.13, 10.0)
        mid = 20 + cells // 2
        path, _, _ = grid_search(cost, (mid, 8), (mid, 50))
        fits = FootprintChecker(occ, RES).free((1.5, (20 + cells / 2) * RES, 0.0))[0]
        print(f"    {cells * RES:.2f}: planner {'yes' if path else 'no '}, footprint {'yes' if fits else 'no'}")


def show_graph():
    print("15.2 graph search in the S-shaped room, from (0.6, 0.6) to (5.4, 3.4) m")
    r_in, _ = footprint_radii(FOOTPRINT)
    cost, _ = inflate(room(), RES, r_in, 0.45, 4.0)
    s, g = cell_of(0.6, 0.6), cell_of(5.4, 3.4)
    for name, w in (("Dijkstra", 0.0), ("A*", 1.0), ("Weighted A* 1.5", 1.5), ("Weighted A* 3", 3.0)):
        t = time.perf_counter()
        path, c, n = grid_search(cost, s, g, w)
        ms = 1e3 * (time.perf_counter() - t)
        print(f"  {name:16s} cost {c * RES:6.3f} m, length {path_length(to_metres(path)):.3f} m, expanded {n:5d}, "
              f"{ms:5.0f} ms")
    blocked = cost >= INSCRIBED
    flat = np.where(blocked, INSCRIBED, 0)
    path, c, n = grid_search(flat, s, g)
    print(f"  length only: A* 8-connected {c * RES:.3f} m, {n} expanded", end="; ")
    path, c, n = theta_star(blocked, s, g)
    print(f"Theta* {c * RES:.3f} m, {n} expanded, {len(path) - 1} segments")
    # inconsistent heuristic on a four-node graph: h(B) is a lower bound but drops by 4 over an edge of cost 1
    edges = {"S": {"A": 3.0, "B": 1.0}, "B": {"A": 1.0}, "A": {"G": 3.0}, "G": {}}
    for label, h in (("consistent", {"S": 5, "A": 3, "B": 4, "G": 0}), ("inconsistent", {"S": 5, "A": 0, "B": 4, "G": 0})):
        res = [small_astar(edges, h, "S", "G", reopen) for reopen in (False, True)]
        print(f"  4-node graph, {label:12s} h: closed set kept {res[0][0]:.0f} ({'-'.join(res[0][1])}), "
              f"reopening {res[1][0]:.0f} ({'-'.join(res[1][1])})")


# --8<-- [start:small]
def small_astar(edges, h, start, goal, reopen):
    """Textbook A* on a dict graph, with or without re-opening closed nodes."""
    g, parent, closed, heap = {start: 0.0}, {start: None}, set(), [(h[start], start)]
    while heap:
        _, u = heapq.heappop(heap)
        if u == goal:
            return g[u], backtrack(parent, u)
        closed.add(u)
        for v, c in edges[u].items():
            if g[u] + c < g.get(v, math.inf) and (reopen or v not in closed):
                g[v], parent[v] = g[u] + c, u
                heapq.heappush(heap, (g[v] + h[v], v))
    return math.inf, []
# --8<-- [end:small]


def show_replan():
    print("15.2 replanning: the robot walks along its plan and finds one 5 x 5 blocked patch at a time")
    r_in, _ = footprint_radii(FOOTPRINT)
    cost, _ = inflate(room(), RES, r_in, 0.45, 4.0)
    blocked = cost >= INSCRIBED
    s, g = cell_of(0.6, 0.6), cell_of(5.4, 3.4)
    ds = DStarLite(blocked, s, g)
    path, c = ds.plan()
    flat = np.where(blocked, INSCRIBED, 0)
    _, c2, n2 = grid_search(flat, s, g)
    print(f"  first plan: D* Lite {c * RES:.3f} m with {ds.expanded} expansions, A* {c2 * RES:.3f} m with {n2}")
    for step in (12, 15, 15):
        ds.expanded = 0
        here = path[step]
        j, i = path[step + 10]
        patch = {(jj, ii): True for jj in range(j - 2, j + 3) for ii in range(i - 2, i + 3)}
        for v in patch:
            blocked[v] = True
        ds.move_and_change(here, patch)
        path, c = ds.plan()
        _, c2, n2 = grid_search(np.where(blocked, INSCRIBED, 0), here, g)
        print(f"  patch 0.5 m ahead: D* Lite {c * RES:.3f} m, {ds.expanded:4d} expansions; "
              f"A* from scratch {c2 * RES:.3f} m, {n2:4d}")


def hybrid_scene():
    occ = room()
    r_in, _ = footprint_radii(FOOTPRINT)
    cost, dist = inflate(occ, RES, r_in, 0.45, 4.0)
    return occ, cost, dist, FootprintChecker(occ, RES, dist=dist)


def show_hybrid():
    print("15.2 A* against Hybrid A* (R = 0.5 m, forward only), start yaw 0, goal yaw 90 deg")
    occ, cost, dist, checker = hybrid_scene()
    s, g = (0.6, 0.6, 0.0), (5.4, 3.0, math.pi / 2)
    t = time.perf_counter()
    path, c, n = grid_search(cost, cell_of(*s[:2]), cell_of(*g[:2]))
    ms = 1e3 * (time.perf_counter() - t)
    p = with_heading(to_metres(path))
    print(f"  A*         : {path_length(p):.3f} m, cost {c * RES:.3f}, {n:5d} expanded, {ms:4.0f} ms, first heading {math.degrees(p[0, 2]):.0f}"
          f" deg, last {math.degrees(p[-1, 2]):.0f} deg, {int((~checker.free(p)).sum())} of {len(p)} poses hit")
    for mode in ("both", "grid", "dubins"):
        t = time.perf_counter()
        q, c, n, shot = hybrid_astar(cost, checker, s, g, 0.5, h_mode=mode)
        ms = 1e3 * (time.perf_counter() - t)
        print(f"  Hybrid A*  : {path_length(q):.3f} m, cost {c:.3f}, {n:5d} expanded, {ms:4.0f} ms, heuristic {mode:6s}, "
              f"analytic tail {shot:.2f} m, max curvature {max_curvature(q):.2f} 1/m, "
              f"{int((~checker.free(q)).sum())} poses hit")
    return p, q


def rrt_world():
    """Point robot, two offset walls; the optimum turns at two corners."""
    return World((6.0, 4.0), [(2.0, 0.0, 2.3, 2.8), (3.7, 1.2, 4.0, 4.0)]), (0.8, 0.8), (5.2, 3.2)


def show_sampling(seeds=10):
    world, s, g = rrt_world()
    best = visibility_optimum(world, s, g)
    print(f"15.3 sampling planners, true optimum {best:.4f} m, median of {seeds} seeds: excess length after n samples")
    marks = (250, 500, 1000, 2000)
    for name, kw in (("RRT, keep the best", dict(star=False)), ("RRT*", {}), ("Informed RRT*", dict(informed=True))):
        t = time.perf_counter()
        h = np.array([rrt(world, s, g, marks[-1], seed=k, **kw)[0] for k in range(seeds)])
        ms = 1e3 * (time.perf_counter() - t) / seeds
        cols = [f"{100 * (np.median(h[:, m - 1]) / best - 1):5.1f} %" for m in marks]
        print(f"  {name:20s}" + "  ".join(cols) + f"   {ms:5.0f} ms per run")
    runs = [rrt_connect(world, s, g, seed=k) for k in range(50)]
    raw = [path_length(p) for p, _ in runs]
    cut = [path_length(shortcut(world, p, seed=k)) for k, (p, _) in enumerate(runs)]
    print(f"  RRT-Connect: median {np.median([n for _, n in runs]):.0f} samples to a path, "
          f"{100 * (np.median(raw) / best - 1):.1f} % too long, after shortcutting {100 * (np.median(cut) / best - 1):.1f} %")
    area = world.size.prod()
    c_min = math.dist(s, g)
    for c in (1.3 * best, 1.02 * best):
        print(f"  ellipse for c_best {c:.2f} m: {math.pi / 4 * c * math.sqrt(c * c - c_min ** 2) / area:.2f} of the map area")
    world, s, g = World((12.0, 8.0), [(5.9, 2.5, 6.1, 4.6)]), (4.8, 4.0), (7.2, 4.0)     # big map, short task
    best = visibility_optimum(world, np.array(s), np.array(g))
    print(f"  12 x 8 m map, goal 2.4 m away, one wall between, optimum {best:.4f} m:")
    for name, kw in (("RRT*", {}), ("Informed RRT*", dict(informed=True))):
        h = np.array([rrt(world, s, g, 1000, seed=k, **kw)[0] for k in range(seeds)])
        print(f"  {name:20s}" + "  ".join(f"{100 * (np.median(h[:, m - 1]) / best - 1):5.1f} %" for m in (250, 500, 1000)))
    c = 1.1 * best
    print(f"  ellipse for c_best {c:.2f} m: {math.pi / 4 * c * math.sqrt(c * c - 2.4 ** 2) / 96:.3f} of the map area")


def show_theory():
    print("15.1 spatio-temporal voxel, 5 Hz updates: seconds until an unseen voxel disappears")
    for model in ("linear", "exponential"):
        print(f"  {model:11s} decay 15: out of view {voxel_lifetime(15, 15, model, False):.1f}, "
              + ", ".join(f"in view a = {a:g}: {voxel_lifetime(15, a, model):.1f}" for a in (0, 1, 5, 15)))
    m, p, n = completeness_samples(8.0, 0.2, 0.3, 24.0)
    first = [int(np.isfinite(rrt(*rrt_world(), 2000, star=False, seed=s)[0]).argmax()) + 1 for s in range(20)]
    print(f"15.3 RRT, path of 8 m with 0.2 m clearance in 24 m^2: {m} balls, hit rate {p:.2e}, "
          f"proof needs {n} samples for 99 %; measured first path: median {np.median(first):.0f}, worst of 20 {max(first)}")
    for d in (2, 3, 6, 7):
        v = informed_volume(1.1, 1.0, d)
        print(f"  d = {d}: neighbours at n = 1e4 {rrt_star_neighbours(1e4, d):7.0f}; informed set for c = 1.1 c_min: "
              f"{v / informed_volume(1.5, 1.0, d):.3f} of the one for 1.5, fills {ball_volume(d) / 2 ** d:.3f} of its box")
    g, std = np.full(28, 0.2), np.full(28, 0.4)
    for lam in (0.1, 0.3, 1.0):
        shift, share = linear_softmin(g, std, lam)
        e = np.random.default_rng(0).normal(size=(200000, 28)) * std
        w = np.exp(-(e @ g - (e @ g).min()) / lam)
        w /= w.sum()
        print(f"16.5 MPPI, linear cost, 28 steps, lambda {lam}: shift {shift[0]:.4f}, sampled {(w @ e).mean():.4f}; "
              f"effective share {share:.2e}, sampled {1 / (w ** 2).sum() / len(w):.2e}")
    for steps in (14, 28, 56):
        for lam in (0.1, 0.3, 1.0):
            path, clearance = local_scene()
            lim = dict(v=0.30, w=1.0, av=0.8, aw=2.0, dv=1.0, dw=2.5)
            mppi, pose, twist, eff = Mppi(lim, steps=steps, temperature=lam), np.zeros(3), (0.0, 0.0), []
            for _ in range(40):
                ahead = path[int(np.linalg.norm(path - pose[:2], axis=1).argmin()):][:41]
                cmd = mppi(pose, twist, ahead, clearance)
                eff.append(mppi.effective)
                twist = smoother_step(twist, cmd, 0.1, lim)
                pose = rollout(pose, np.array([twist[0]]), np.array([twist[1]]), 0.1, 1)[0, 0]
            print(f"  post scene, first 4 s, {steps} steps, lambda {lam}: {np.median(eff):6.1f} of 1000 samples effective")
    x = np.linspace(0, 4, 81)
    left, right = (np.column_stack([x, side * 0.4 * np.sin(np.pi * x / 4)]) for side in (1, -1))
    a, b = swept_angle(left, (2.0, 0.05)), swept_angle(right, (2.0, 0.05))
    print(f"16.5 angle swept around the post: left {a:.4f}, right {b:.4f}, difference / 2 pi = {(b - a) / (2 * math.pi):.6f}")


def show_pursuit():
    print("16.5 Pure Pursuit, linearised: wn = sqrt(2) v / L, damping 0.707; repo A lookahead time 1.5 s")
    print(f"  wn = {SQRT2 / 1.5:.3f} rad/s while 0.25 <= 1.5 v <= 0.7 m; at v = 0.2 m/s L = 0.30 m")
    x2 = 2 + 2 * SQRT2
    x = math.sqrt(x2)
    print(f"  pure delay: crossover wL/v = {x:.3f}, phase margin {math.degrees(math.atan(x)):.1f} deg, "
          f"stable while L > {x / math.atan(x):.2f} v T")
    for ratio in (1.5, 1.8, 2.1, 3.0):
        print(f"    L = {ratio:.1f} v T: 30 mm offset ends as {1e3 * delayed_pursuit(ratio):7.1f} mm after 40 L/v")
    for v in (0.20, 0.10):
        print(f"  yaw rate limit 0.4 rad/s at v = {v:.2f} m/s: tightest radius {v / 0.4:.2f} m")
    p = np.array([0.32, 0.24])
    print(f"  carrot {p}: curvature {2 * p[1] / (p @ p):.2f} 1/m, radius {(p @ p) / (2 * p[1]):.3f} m")


def delayed_pursuit(ratio, v=0.2, L=0.3, dt=0.001, e0=0.03):
    """Straight path, yaw rate applied T = L / (ratio v) late. Returns the largest offset of the last 20 %."""
    T = L / (ratio * v)
    n, k = int(40 * L / v / dt), max(1, round(T / dt))
    y, th, queue, out = e0, 0.0, [0.0] * k, []
    for i in range(n):
        side = -y
        ahead = math.sqrt(max(L * L - side * side, 1e-9))
        local_y = -math.sin(th) * ahead + math.cos(th) * side
        queue.append(2 * v * local_y / L ** 2)
        th += queue.pop(0) * dt
        y += v * math.sin(th) * dt
        if abs(y) > 0.29:
            return math.inf
        if i > 0.8 * n:
            out.append(abs(y))
    return max(out)


def l_path(leg=2.0, step=0.02):
    """Two straight legs with a sharp 90-degree corner."""
    a = np.arange(0, leg, step)
    return np.vstack([np.column_stack([a, 0 * a]), np.column_stack([leg + 0 * a, a]), [[leg, leg]]])


def densify(xy, step=0.02):
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(xy[:, :2], axis=0), axis=1))]
    keep = np.r_[True, np.diff(s) > 1e-9]
    t = np.linspace(0, s[-1], int(s[-1] / step) + 1)
    return np.column_stack([np.interp(t, s[keep], xy[keep, 0]), np.interp(t, s[keep], xy[keep, 1])])


def show_track():
    print("16.5 Pure Pursuit (fixed speed, L = 0.40 or 0.30) against Regulated Pure Pursuit, limits of repo A")
    occ, cost, dist, checker = hybrid_scene()
    s, g = (0.6, 0.6, 0.0), (5.4, 3.0, math.pi / 2)
    a = densify(to_metres(grid_search(cost, cell_of(*s[:2]), cell_of(*g[:2]))[0]))
    h = hybrid_astar(cost, checker, s, g, 0.5)[0]
    h = densify(h)
    fast = dict(SMOOTHER_A, v=0.6)                              # the yaw rate limit stays at 0.4 rad/s
    cases = [("sharp corner", l_path(), (0, 0, 0), SMOOTHER_A, RPP_A), ("A* path", a, s, SMOOTHER_A, RPP_A),
             ("Hybrid A* path", h, s, SMOOTHER_A, RPP_A),
             ("Hybrid, 0.5 m/s", h, s, fast, dict(RPP_A, v_max=0.5))]
    for name, path, pose, lim, cfg in cases:
        for label, ctrl, look in (("PP 0.40", pure_pursuit, 0.4), ("PP 0.30", pure_pursuit, 0.3),
                                  ("RPP", regulated_pure_pursuit, 0.0)):
            log, t = track(path, ctrl, dict(cfg, lookahead=look), pose, lim)
            sat = np.mean(np.abs(log[:, 6]) > lim["w"] + 1e-9)
            hit = "-" if name == "sharp corner" else int((~checker.free(log[::10, :3])).sum())
            print(f"  {name:16s} {label:7s}: {t:5.1f} s, off path max {1e3 * log[:, 5].max():4.0f} mm, "
                  f"RMS {1e3 * math.sqrt(np.mean(log[:, 5] ** 2)):4.0f} mm, yaw rate asked above the limit {100 * sat:3.0f} %"
                  f", v min {log[100:-100, 3].min():.2f}, collisions {hit}")


def local_scene():
    """A straight 4 m path with an unexpected round post slightly left of it."""
    post = np.array([[2.0, 0.05, 0.10]])                        # x, y, radius

    def clearance(x, y):
        return np.min([np.hypot(x - px, y - py) - r for px, py, r in post], axis=0)
    path = np.column_stack([np.arange(0, 4.01, 0.05), np.zeros(81)])
    return path, clearance


def drive_local(kind, seconds=40.0, dt=0.1, robot=0.18, **options):
    path, clearance = local_scene()
    lim = dict(v=0.30, w=1.0, av=0.8, aw=2.0, dv=1.0, dw=2.5)
    pose, twist, log, spent = np.array([0.0, 0.0, 0.0]), (0.0, 0.0), [], []
    mppi = Mppi(lim, **options) if kind == "mppi" else None
    for n in range(int(seconds / dt)):
        ahead = path[int(np.linalg.norm(path - pose[:2], axis=1).argmin()):]
        ahead = ahead[:41]
        t = time.perf_counter()
        if kind == "pp":
            cmd = pure_pursuit(body_frame(pose, ahead), twist[0], dict(v_max=0.3, lookahead=0.4))
        elif kind == "dwa":
            cmd = dwa(pose, twist, ahead, clearance, lim, robot=robot, **options) or (0.0, 0.0)
        else:
            cmd = mppi(pose, twist, ahead, clearance, robot)
        spent.append(time.perf_counter() - t)
        twist = smoother_step(twist, cmd, dt, lim)
        pose = rollout(pose, np.array([twist[0]]), np.array([twist[1]]), dt, 1)[0, 0]
        log.append((*pose, *twist, float(clearance(pose[0], pose[1])) - robot))
        if np.linalg.norm(pose[:2] - path[-1]) < 0.15:
            break
    return np.array(log), (n + 1) * dt, 1e3 * float(np.median(spent))


def show_local():
    print("16.5 a post of radius 0.10 m stands on the path; robot radius 0.18 m; 0.30 m/s, 1.0 rad/s")
    timid = dict(weights=(1.0, 0.8, 0.15))
    for kind, name, kw in (("pp", "Pure Pursuit", {}), ("dwa", "DWA, path first", timid), ("dwa", "DWA", {}),
                           ("mppi", "MPPI", {})):
        log, t, ms = drive_local(kind, **kw)
        end = "arrives" if math.hypot(log[-1, 0] - 4.0, log[-1, 1]) < 0.16 else f"stuck at x = {log[-1, 0]:.2f} m"
        print(f"  {name:15s}: {end} after {t:4.1f} s, smallest gap {1e3 * log[:, 5].min():5.0f} mm, "
              f"largest offset {log[:, 1][np.abs(log[:, 1]).argmax()]:+.2f} m, {ms:.1f} ms per step")
    _, clearance = local_scene()
    lim = dict(v=0.30, w=1.0, av=0.8, aw=2.0, dv=1.0, dw=2.5)
    for side in (1, -1):
        x = np.linspace(0, 4, 18)[1:-1]
        guess = np.column_stack([x, side * 0.1 * np.sin(np.pi * x / 4), 0 * x])
        t = time.perf_counter()
        poses, dt, c = teb(np.zeros(3), np.array([4.0, 0, 0]), guess, clearance, lim)
        ms = 1e3 * (time.perf_counter() - t)
        fine = densify(poses)
        gap = (clearance(fine[:, 0], fine[:, 1]) - 0.18).min()
        top = (np.linalg.norm(np.diff(poses[:, :2], axis=0), axis=1) / dt).max()
        print(f"  TEB, guess on the {'left ' if side > 0 else 'right'}: {dt.sum():.2f} s, passes at y = "
              f"{fine[np.abs(fine[:, 0] - 2).argmin(), 1]:+.2f} m, smallest gap {1e3 * gap:.0f} mm, "
              f"top speed {top:.3f} m/s, {ms:.0f} ms")


SECTIONS = dict(cost=show_cost, graph=show_graph, replan=show_replan, hybrid=show_hybrid, sampling=show_sampling, theory=show_theory,
                pursuit=show_pursuit, track=show_track, local=show_local)

if __name__ == "__main__":
    for name in sys.argv[1:] or SECTIONS:
        SECTIONS[name]()
