"""What explore, clean and plans compute on a map. Nothing here knows ROS: a map is an array [row, column] with -1 unknown, 0 free, 100 wall."""
from collections import deque

import numpy as np

STEPS = ((0, 1), (1, 0), (0, -1), (-1, 0))


# --8<-- [start:passable]
def passable(grid, radius):
    """Cells where the centre of a robot of `radius` [cells] fits: known, free, and no wall closer than that."""
    blocked = grid > 50
    out = (grid >= 0) & ~blocked
    r = int(np.ceil(radius))
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if dx * dx + dy * dy <= radius * radius:
                moved = np.zeros_like(blocked)
                moved[max(dy, 0):blocked.shape[0] + min(dy, 0), max(dx, 0):blocked.shape[1] + min(dx, 0)] = \
                    blocked[max(-dy, 0):blocked.shape[0] + min(-dy, 0), max(-dx, 0):blocked.shape[1] + min(-dx, 0)]
                out &= ~moved
    return out
# --8<-- [end:passable]


# --8<-- [start:distances]
def distances(ok, start):
    """Steps from `start` to every cell of `ok`, -1 where there is no way: the wavefront of the lesson on grids."""
    dist = np.full(ok.shape, -1)
    dist[start] = 0
    todo = deque([start])
    while todo:
        y, x = todo.popleft()
        for dy, dx in STEPS:
            a, b = y + dy, x + dx
            if 0 <= a < ok.shape[0] and 0 <= b < ok.shape[1] and ok[a, b] and dist[a, b] < 0:
                dist[a, b] = dist[y, x] + 1
                todo.append((a, b))
    return dist
# --8<-- [end:distances]


# --8<-- [start:frontiers]
def frontiers(grid, min_size):
    """Groups of free cells that touch an unknown one, each at least `min_size` cells long."""
    free, unknown = (grid >= 0) & (grid <= 50), np.pad(grid < 0, 1)
    edge = free & (unknown[:-2, 1:-1] | unknown[2:, 1:-1] | unknown[1:-1, :-2] | unknown[1:-1, 2:])
    groups = []
    while edge.any():
        first = tuple(np.argwhere(edge)[0])
        edge[first] = False
        group, todo = [first], [first]
        while todo:
            y, x = todo.pop()
            for a, b in np.argwhere(edge[max(y - 1, 0):y + 2, max(x - 1, 0):x + 2]) + (max(y - 1, 0), max(x - 1, 0)):
                edge[a, b] = False
                group.append((a, b))
                todo.append((a, b))
        if len(group) >= min_size:
            groups.append(np.array(group))
    return groups
# --8<-- [end:frontiers]


# --8<-- [start:view]
def viewpoints(groups, dist, reach):
    """For each frontier the reachable cell from which to look at it, as (steps to go, cell), nearest first."""
    out = []
    ys, xs = np.nonzero(dist >= 0)
    for group in groups:
        middle = group[np.argmin(np.hypot(*(group - group.mean(axis=0)).T))]        # a cell of the group, not its centroid
        away = np.hypot(ys - middle[0], xs - middle[1])
        near = away <= reach
        if near.any():
            best = np.argmin(np.where(near, away, np.inf))
            out.append((int(dist[ys[best], xs[best]]), (int(ys[best]), int(xs[best]))))
    return sorted(out)
# --8<-- [end:view]


# --8<-- [start:strips]
def strips(ok, width, min_length):
    """Straight pieces (row, first column, last column), `width` cells apart, that together sweep the cells of `ok`."""
    out = []
    rows = np.nonzero(ok.any(axis=1))[0]
    for y in range(rows[0], rows[-1] + 1, width):
        line = np.pad(ok[y].astype(int), 1)
        starts, ends = np.nonzero(np.diff(line) == 1)[0], np.nonzero(np.diff(line) == -1)[0] - 1
        out += [(int(y), int(a), int(b)) for a, b in zip(starts, ends) if b - a >= min_length]
    return out


def next_strip(todo, ok, here):
    """The piece whose nearer end takes the fewest steps, as (steps, piece, begin at its last column?). None: nothing reachable."""
    dist = distances(ok, here)
    ends = [(int(dist[y, b if flip else a]), (y, a, b), flip) for y, a, b in todo for flip in (False, True) if dist[y, b if flip else a] >= 0]
    return min(ends, default=None)
# --8<-- [end:strips]


def covered(ok, cells, radius):
    """Share of the cells of `ok` that a tool of `radius` [cells] passed over while its centre visited `cells`."""
    ys, xs = np.nonzero(ok)
    c = np.unique(np.array(cells), axis=0)
    seen = np.zeros(len(ys), bool)
    for y, x in c:
        seen |= (ys - y) ** 2 + (xs - x) ** 2 <= radius * radius
    return seen.mean()


# --8<-- [start:measure]
def measure(points, walls):
    """Length [m], sum of the turns [rad] and smallest distance to a wall [m] of a path (N x 2)."""
    step = np.diff(points, axis=0)
    step = step[np.hypot(*step.T) > 1e-6]
    heading = np.arctan2(step[:, 1], step[:, 0])
    turn = np.abs(np.arctan2(np.sin(np.diff(heading)), np.cos(np.diff(heading)))).sum()
    gap = min(np.hypot(*(walls - p).T).min() for p in points)
    return float(np.hypot(*step.T).sum()), float(turn), float(gap)
# --8<-- [end:measure]
