"""Measure and patch the fleet of _references/sorting-robot-sim (needs mujoco, numpy, pyyaml).

    python3 docs/scripts/repo_b_fleet_lab.py --minutes 10 --variant base
    python3 docs/scripts/repo_b_fleet_lab.py --quick          # planner and geometry only, a few seconds
    python3 docs/scripts/repo_b_fleet_lab.py --head-on        # two robots sent through the ROS bridge logic

The code of the repo runs unmodified; every variant is a small patch applied in memory:
  reverse   leave a pick cell / dock backwards for ONE cell, as planned (Dispatcher.drive)
  waits     waits_for() also reports the robot behind the dead-end rule (Traffic.waits_for)
  turns     A* heuristic that counts turns and reversing (Traffic.plan)
"""
import argparse
import heapq
import inspect
import json
import math
import sys
import textwrap
import time
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2] / "_references/sorting-robot-sim"
VARIANTS = ("reverse", "waits", "turns")


# --8<-- [start:clearance]
TRAY = 0.52                       # m, square tray, wider than the body


def turn_radius(tray=TRAY):
    """Half diagonal: the circle swept by the tray when the robot turns on the spot."""
    return tray / math.sqrt(2)


def slack(cell, tray=TRAY, turning=1):
    """How far one robot may be off its cell centre before trays of neighbour cells can touch."""
    other = turn_radius(tray) if turning == 2 else tray / 2
    return cell - turn_radius(tray) - other
# --8<-- [end:clearance]


# --8<-- [start:turn_heuristic]
def turn_distance(traffic, goal, rot, rev, dirs):
    """Exact time-to-go (steps) on (cell, heading), ignoring the other robots: backwards Dijkstra."""
    grid, allowed = traffic.G, traffic.rules.allowed
    dist = {(goal, hd): 0 for hd in range(4)}
    heap = [(0, goal, hd) for hd in range(4)]
    while heap:
        g, c, hd = heapq.heappop(heap)
        if g > dist[(c, hd)]:
            continue
        before = [(c, (hd + 1) % 4, rot), (c, (hd + 3) % 4, rot)]          # turned on the spot
        if grid.kind(*c) != "I" or c == goal:                              # came forwards
            before.append(((c[0] - dirs[hd][0], c[1] - dirs[hd][1]), hd, 1))
        if grid.kind(*c) != "I":                                           # came backwards out of a dead end
            p = (c[0] + dirs[hd][0], c[1] + dirs[hd][1])
            if grid.kind(*p) in "IC":
                before.append((p, hd, rev))
        for p, h, cost in before:
            if p != c and not allowed(p, c):
                continue
            if g + cost < dist.get((p, h), math.inf):
                dist[(p, h)] = g + cost
                heapq.heappush(heap, (g + cost, p, h))
    return dist
# --8<-- [end:turn_heuristic]


def patched(func, *changes):
    """Copy of a function of the repo with a few source lines replaced (each must match once)."""
    src = textwrap.dedent(inspect.getsource(func))
    for old, new in changes:
        if src.count(old) != 1:
            raise RuntimeError(f"patch does not fit: {old!r}")
        src = src.replace(old, new)
    scope = dict(func.__globals__)
    exec(compile(src, func.__qualname__, "exec"), scope)
    return scope[func.__name__]


def variant_classes(names):
    """Traffic and Dispatcher of the repo with the chosen patches."""
    from sim import dispatch, traffic

    class Traffic(traffic.Traffic):
        pass

    class Dispatcher(dispatch.Dispatcher):
        pass

    if "turns" in names:
        cache = {}

        def h_turn(self, goal):
            if goal not in cache:
                cache[goal] = turn_distance(self, goal, traffic.ROT, traffic.REV, traffic.DIRS)
            return cache[goal]

        Traffic.h_turn = h_turn
        Traffic.plan = patched(
            traffic.Traffic.plan,
            ("hmap = self.h(goal)", "hmap = self.h_turn(goal)"),
            ("h_start = hmap.get(start)", "h_start = hmap.get((start, heading))"),
            ("hv = hmap.get(s2[0], h_start if s2[0] == start else None)", "hv = hmap.get((s2[0], s2[1]))"))
    if "waits" in names:
        # --8<-- [start:waits_for]
        def waits_for(self, me):
            r = self.route[me]
            cells, idx = r["cells"], r["granted"] + 1
            if idx >= len(cells) or r["granted"] > r["entered"]:
                return None
            nxt = [cells[idx]]
            if idx + 1 == len(cells) - 1 and self.dead_end(cells[idx + 1]):
                nxt.append(cells[idx + 1])                      # advance() also refuses because of this one
            for c in nxt:
                if self.owner.get(c) not in (None, me):
                    return self.owner[c]
            return None
        # --8<-- [end:waits_for]
        Traffic.waits_for = waits_for
    if "reverse" in names:
        Dispatcher.drive = patched(
            dispatch.Dispatcher.drive,
            ("while k + 1 < len(ahead)", 'while self.G.kind(*ahead[0]) not in "IC" and k + 1 < len(ahead)'))
    return Traffic, Dispatcher


class Watch:
    """Counts what the summary of the repo does not show."""

    def __init__(self, disp, grid, dt):
        self.disp, self.grid, self.dt = disp, grid, dt
        self.share = Counter()
        self.waiting = Counter()                 # robots standing still with a route left
        self.spin_in_pick = Counter()            # robot -> seconds turning on the spot under a chute
        self.gap = defaultdict(lambda: 9.9)
        self.touch = 0.0                         # s with two trays overlapping
        self.plan_time, self.plan_expand, self.plan_ok = [], [], []
        self.legs = []                           # (planned s, real s)
        self.open_legs = {}
        self.stand_still = {}                    # robot -> since when it cannot go on
        self.longest_wait = 0.0
        self.close = {}                          # pair -> the moment it was closest
        plan, commit = disp.T.plan, disp.T.commit

        def timed(*a, **k):
            n0, t0 = disp.T.stats["expand"], time.perf_counter()
            out = plan(*a, **k)
            self.plan_time.append(time.perf_counter() - t0)
            self.plan_expand.append(disp.T.stats["expand"] - n0)
            self.plan_ok.append(out is not None)
            return out

        def noted(me, path, cell, stay=None):
            s = path["states"]
            self.open_legs[me] = (disp.d.time, (s[-1][2] - s[0][2]) * 0.8, s[-1][0])
            return commit(me, path, cell, stay)

        disp.T.plan, disp.T.commit = timed, noted

    def step(self):
        d, now = self.disp, self.disp.d.time
        xy, yaw = [], []
        for n, rb in d.fleet.items():
            self.share[d.state[n]] += self.dt
            xy.append(rb.xy)
            yaw.append(rb.yaw)
            r = d.T.route[n]
            stuck = r["granted"] == r["entered"] and not d.T.done(n)
            if stuck:
                self.waiting[d.state[n]] += self.dt
                self.longest_wait = max(self.longest_wait, now - self.stand_still.setdefault(n, now))
            else:
                self.stand_still.pop(n, None)
            cell = self.grid.cell(*rb.xy)
            w = d.d.qvel[d.m.jnt_dofadr[d.m.body(f"{n}/agv").jntadr[0]] + 5]
            if self.grid.kind(*cell) == "I" and abs(w) > 0.5:
                self.spin_in_pick[n] += self.dt
            if n in self.open_legs and d.T.done(n) and rb.ctl.idle():
                t0, planned, goal = self.open_legs.pop(n)
                if planned > 0 and r["cells"][-1] == goal:
                    self.legs.append((planned, now - t0))
        names = list(d.fleet)
        for i, j in close_pairs(np.array(xy), 2 * turn_radius()):
            hit = overlap(xy[i], yaw[i], xy[j], yaw[j])
            self.touch += self.dt * hit
            gap = float(np.linalg.norm(xy[i] - xy[j]))
            if gap < min(0.7, self.close.get((names[i], names[j]), (9.9,))[0]):
                self.close[(names[i], names[j])] = (gap, round(now, 1), hit, *(self.describe(names[k]) for k in (i, j)))

    def describe(self, n):
        """State, offset from the cell centre (m) and yaw rate (rad/s) of one robot."""
        d, rb = self.disp, self.disp.fleet[n]
        w = d.d.qvel[d.m.jnt_dofadr[d.m.body(f"{n}/agv").jntadr[0]] + 5]
        off = np.abs(rb.xy - np.array(self.grid.xy(*self.grid.cell(*rb.xy))))
        return d.state[n], round(float(off.max()), 3), round(float(w), 2)


def close_pairs(xy, dist):
    d = np.linalg.norm(xy[:, None] - xy[None], axis=2)
    i, j = np.nonzero(np.triu(d < dist, 1))
    return list(zip(i.tolist(), j.tolist()))


def overlap(p, a, q, b, half=TRAY / 2):
    """Separating axis test of two squares (the trays seen from above)."""
    d = np.asarray(q) - np.asarray(p)
    for th in (a, a + math.pi / 2, b, b + math.pi / 2):
        n = np.array([math.cos(th), math.sin(th)])
        reach = half * sum(abs(math.cos(x - th)) + abs(math.sin(x - th)) for x in (a, b))
        if abs(d @ n) > reach:
            return False
    return True


def run(minutes, names=(), rate=1800.0, seed=11, every=10):
    sys.path.insert(0, str(REPO))
    import mujoco
    from sim import dispatch, load_map
    from sim.conveyor import Conveyors
    from sim.grid import GridMap
    from sim.orders import Orders
    from sim.scene import build
    from sim.station import Stations

    gm = load_map()
    grid = GridMap(gm)
    m, d, fleet, parcels = build(gm, parcels="pool")
    conv, stations, orders = Conveyors(m, gm, parcels), Stations(m, gm), Orders(gm, rate, seed)
    traffic_cls, dispatcher_cls = variant_classes(names)
    keep, dispatch.Traffic = dispatch.Traffic, traffic_cls
    try:
        disp = dispatcher_cls(m, d, gm, grid, fleet, conv, stations, orders)
    finally:
        dispatch.Traffic = keep
    watch = Watch(disp, grid, every * m.opt.timestep)
    spent = Counter()
    wall = time.perf_counter()
    while d.time < minutes * 60:
        t0 = time.perf_counter()
        disp.step()
        spent["dispatch"] += time.perf_counter() - t0
        watch.step()
        for _ in range(every):
            t0 = time.perf_counter()
            conv.drive(d, disp.stopped)
            for r in fleet:
                r.update(d.time, d, gm["floor_z"])
            t1 = time.perf_counter()
            mujoco.mj_step(m, d)
            spent["control"] += t1 - t0
            spent["physics"] += time.perf_counter() - t1
    wall = time.perf_counter() - wall
    late = [t for t in disp.feeder.delivered if t > 120]
    s = orders.summary(120)
    plan = np.array(watch.plan_time) * 1e3
    legs = np.array(watch.legs)
    total = sum(watch.share.values())
    return {
        "variant": "+".join(names) or "base", "minutes": minutes, "rate": rate, "seed": seed,
        "per_hour": len(late) / ((minutes * 60 - 120) / 3600) if minutes > 2 else None,
        "wait_avg": s["wait_avg"], "wait_p90": s["wait_p90"], "arrived": s["arrived"], "picked": s["picked"],
        "done": s["done"], "right_bag": s["right_bag"],
        "trips": disp.trips, "plans": disp.T.stats["plans"], "fails": disp.T.stats["fails"],
        "resolved": disp.deadlocks, "min_gap": disp.min_gap, "touch_s": watch.touch,
        "closest": sorted(watch.close.values())[:6], "spin_in_pick_s": sum(watch.spin_in_pick.values()), "longest_wait": watch.longest_wait,
        "plan_ms": [float(np.mean(plan)), float(np.percentile(plan, 95)), float(plan.max())],
        "expand": float(np.mean(watch.plan_expand)),
        "expand_ok": float(np.mean([e for e, ok in zip(watch.plan_expand, watch.plan_ok) if ok])),
        "leg_ratio": float(legs[:, 1].sum() / legs[:, 0].sum()) if len(legs) else None,
        "share": {k: v / total for k, v in watch.share.most_common()},
        "waiting": {k: v / total for k, v in watch.waiting.most_common()},
        "cpu": {k: v / wall for k, v in spent.items()}, "speed": minutes * 60 / wall,
    }


def head_on(seconds=8.0):
    """Two robots sent towards each other with route_to(), the way sim_bridge.py does it (no reservation).

    Returns (smallest centre distance (m), first time the robots touch (s) or None, largest contact force (N))."""
    sys.path.insert(0, str(REPO))
    import mujoco
    from sim import load_map
    from sim.grid import GridMap
    from sim.scene import build
    gm = load_map()
    grid = GridMap(gm)
    m, d, fleet, _ = build(gm, parcels=False)
    pair, cells = fleet[:2], ((20, 12), (30, 12))
    for rb, c, yaw in zip(pair, cells, (0.0, math.pi)):
        a = m.jnt_qposadr[m.body(rb.body).jntadr[0]]
        d.qpos[a:a + 2] = grid.xy(*c)
        d.qpos[a + 3:a + 7] = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
    mujoco.mj_forward(m, d)
    root = {m.body(rb.body).rootid[0] for rb in pair}
    for rb, goal in zip(pair, cells[::-1]):
        rb.route_to(grid, goal)
    near, touch, peak, f = 9.9, None, 0.0, np.zeros(6)
    while d.time < seconds:
        for rb in pair:
            rb.update(d.time, d, gm["floor_z"])
        mujoco.mj_step(m, d)
        near = min(near, float(np.linalg.norm(pair[0].xy - pair[1].xy)))
        for k in range(d.ncon):
            if {int(m.body_rootid[m.geom_bodyid[g]]) for g in d.contact[k].geom} == root:
                mujoco.mj_contactForce(m, d, k, f)
                touch, peak = touch or d.time, max(peak, float(np.linalg.norm(f[:3])))
    return near, touch, peak


# ---------------------------------------------------------------------------- planner only
def planner_bench(trials=200, seed=0):
    """Same random requests on an empty floor for both heuristics: (states expanded, cost)."""
    sys.path.insert(0, str(REPO))
    from sim import load_map
    from sim.grid import GridMap
    gm = load_map()
    grid = GridMap(gm)
    rng = np.random.default_rng(seed)
    jobs = []
    for _ in range(trials):
        p = tuple(gm["pickups"][rng.integers(len(gm["pickups"]))]["cell"])
        jobs.append((p, 1, tuple(gm["holes"][rng.integers(len(gm["holes"]))]["drop_from"])))
    out = {}
    for names in ((), ("turns",)):
        cls, _ = variant_classes(names)
        t = cls(gm, grid)
        n, cost, wall = [], [], []
        for start, hd, goal in jobs:
            before, t0 = t.stats["expand"], time.perf_counter()
            path = t.plan("R", start, hd, goal, 0)
            wall.append(time.perf_counter() - t0)
            n.append(t.stats["expand"] - before)
            cost.append(path["states"][-1][2])
        out["turns" if names else "base"] = (np.array(n), np.array(cost), np.array(wall))
    return out


# --8<-- [start:motion_time]
def straight_time(dist, v=1.2, a=0.8):
    """Rest to rest with limited speed and acceleration (s)."""
    return dist / v + v / a if dist > v * v / a else 2 * math.sqrt(dist / a)


def turn_time(angle, tol, k=3.0, w=2.0):
    """omega = min(w, k*err): saturated first, then exponential down to `tol` (s)."""
    knee = w / k
    return max(angle - knee, 0.0) / w + math.log(min(angle, knee) / tol) / k
# --8<-- [end:motion_time]


# --8<-- [start:tray]
HINGE, BASE, ARM, OFF = (-0.24, 0.27), (-0.04, 0.05), 0.16, 0.0075     # m, (y, z) in the robot frame


def rod(tilt):
    """Distance base pin -> rod pin for a tray angle (rad): the 'inverse kinematics' of the tray."""
    y = HINGE[0] + ARM * math.cos(tilt) - OFF * math.sin(tilt) - BASE[0]
    z = HINGE[1] + ARM * math.sin(tilt) + OFF * math.cos(tilt) - BASE[1]
    return math.hypot(y, z)


def lever(tilt, h=1e-6):
    """Moment arm dL/dtilt (m): torque on the hinge = force * lever."""
    return (rod(tilt + h) - rod(tilt - h)) / (2 * h)
# --8<-- [end:tray]


def tip(payload, seconds=3.0, pressure=6e5):
    """Tilt (deg) the pneumatic cylinder of robot.xml reaches with `payload` kg at the centre of the tray."""
    import mujoco
    spec = mujoco.MjSpec.from_file(str(REPO / "models/robot/robot.xml"))
    spec.worldbody.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[5, 5, 0.1])
    m = spec.compile()
    m.body_mass[m.body("tray").id] += payload            # point mass at the centre of mass of the tray
    d = mujoco.MjData(m)
    d.ctrl[m.actuator("cyl").id] = pressure
    for _ in range(round(seconds / m.opt.timestep)):
        mujoco.mj_step(m, d)
    up = m.body("agv").id if m.body("agv").id >= 0 else 1
    tray = d.xmat[m.body("tray").id].reshape(3, 3).T @ d.xmat[up].reshape(3, 3)
    return math.degrees(math.acos(max(-1.0, min(1.0, tray[2, 2]))))


def payload_limit(force=294.5, tray=4.8, arm=0.245):
    """Heaviest payload (kg) the cylinder can start to lift from the horizontal position."""
    return force * lever(0.0) / (9.81 * arm) - tray


def show_quick():
    print(f"turning circle {turn_radius() * 1e3:.0f} mm; allowed offset in a {0.8} m cell: "
          f"one turning {slack(0.8) * 1e3:.0f} mm, both turning {slack(0.8, turning=2) * 1e3:.0f} mm")
    for d in (0.8, 1.6, 2.4, 8.0):
        print(f"straight {d:.1f} m: {straight_time(d):.2f} s, planned {d / 0.8 * 0.8:.1f} s")
    print(f"turn 90 deg to 10 deg {turn_time(math.pi / 2, math.radians(10)):.2f} s, to 2 deg "
          f"{turn_time(math.pi / 2, math.radians(2)):.2f} s, planned 1.6 s")
    for deg in (0, 10, 20, 30, 40):
        a = math.radians(deg)
        print(f"tilt {deg:2d} deg: rod {rod(a) * 1e3:.1f} mm, lever {lever(a) * 1e3:.1f} mm, "
              f"torque at 294.5 N {294.5 * lever(a):.1f} N.m")
    print(f"heaviest payload the simulated cylinder can lift: {payload_limit():.1f} kg; reached tilt "
          + ", ".join(f"{p} kg {tip(p):.0f} deg" for p in (0, 3, 10, 14, 16, 20)))
    b = planner_bench()
    for k, (n, cost, wall) in b.items():
        print(f"{k:6s} expanded mean {n.mean():7.0f} p95 {np.percentile(n, 95):7.0f}  cost mean {cost.mean():.2f} steps  "
              f"{wall.mean() * 1e3:.1f} ms")
    worse = b["base"][1] - b["turns"][1]
    print(f"base path longer in {np.mean(worse > 0) * 100:.0f} % of jobs, at most {worse.max()} steps")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--head-on", action="store_true", help="two robots driven by the ROS bridge logic")
    ap.add_argument("--minutes", type=float, default=10.0)
    ap.add_argument("--variant", default="base", help="base, or names joined with +: " + ", ".join(VARIANTS))
    ap.add_argument("--rate", type=float, default=1800.0)
    ap.add_argument("--seed", type=int, default=11)
    args = ap.parse_args()
    if args.quick:
        show_quick()
        return
    if args.head_on:
        near, touch, peak = head_on()
        print(f"smallest centre distance {near:.2f} m, first contact {touch and round(touch, 2)} s, peak force {peak:.0f} N")
        return
    names = () if args.variant == "base" else tuple(args.variant.split("+"))
    if set(names) - set(VARIANTS):
        ap.error(f"unknown variant, use {VARIANTS}")
    print(json.dumps(run(args.minutes, names, args.rate, args.seed), indent=1))


if __name__ == "__main__":
    main()
