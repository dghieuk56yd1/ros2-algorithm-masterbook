#!/usr/bin/env python3
"""Chapter 12: Monte Carlo localization on a known map, with the choices made by nav2_amcl.

Run from the repo root to print every number used in the chapter (about 1 minute on 4 cores):
    python3 docs/scripts/amcl_localization.py
Units are SI (m, rad, s) unless a name says otherwise. Requires numpy.
Frames: map (M), odom (O), base_footprint (B), laser_frame (L). A pose (x, y, theta) maps the child
frame to the parent.
"""
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import lidar_scan as c3  # noqa: E402
from lidar_scan import compose, invert  # noqa: E402

# amcl section of nav2_params.yaml in repo A.
CONFIG = dict(alpha=(0.2, 0.2, 0.2, 0.2), z_hit=0.5, z_rand=0.5, sigma=0.2, max_beams=60,
              n_min=500, n_max=2000, err=0.05, z=0.99, min_d=0.10, min_a=0.15,
              model="nav2", a_slow=0.0, a_fast=0.0)
D_MAX, R_MAX = 2.0, 8.0          # laser_likelihood_max_dist, laser_max_range
BIN = np.array([0.5, 0.5, math.radians(10)])         # histogram cell of nav2_amcl: m, m, rad
INIT_STD = (0.5, 0.5, math.pi / 12)                  # default initial covariance of nav2_amcl


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


# --8<-- [start:field]
class Field:
    """Distance from every cell of an occupancy grid to the nearest occupied cell, capped at d_max."""

    def __init__(self, occupied, res, origin, d_max=D_MAX):
        """occupied: (ny, nx) bool. origin: lower-left corner of cell (0, 0), as in OccupancyGrid."""
        sq = np.where(occupied, 0.0, np.inf)
        for _ in range(2):                       # exact squared distance: rows, then columns
            i = np.arange(sq.shape[1])
            sq = (sq[:, None, :] + (i[:, None] - i) ** 2).min(axis=2).T
        self.dist = np.minimum(res * np.sqrt(sq), d_max)
        self.res, self.origin, self.d_max = res, origin, d_max
        self.free = np.argwhere(~occupied)

    def __call__(self, x, y):
        i = np.floor((x - self.origin[0]) / self.res).astype(int)
        j = np.floor((y - self.origin[1]) / self.res).astype(int)
        ny, nx = self.dist.shape
        inside = (i >= 0) & (i < nx) & (j >= 0) & (j < ny)
        return np.where(inside, self.dist[j.clip(0, ny - 1), i.clip(0, nx - 1)], self.d_max)
# --8<-- [end:field]


# --8<-- [start:motion]
def sample_motion(poses, old, new, alpha, rng):
    """Move the particles (n, 3) by the odometry change old -> new, plus noise."""
    a1, a2, a3, a4 = alpha
    trans = math.hypot(new[0] - old[0], new[1] - old[1])
    rot1 = wrap(math.atan2(new[1] - old[1], new[0] - old[0]) - old[2]) if trans >= 0.01 else 0.0
    rot2 = wrap(new[2] - old[2] - rot1)
    n1, n2 = (min(abs(r), math.pi - abs(r)) for r in (rot1, rot2))      # reversing is not a U-turn
    noise = rng.standard_normal((3, len(poses)))
    r1 = rot1 + noise[0] * math.sqrt(a1 * n1**2 + a2 * trans**2)
    d = trans + noise[1] * math.sqrt(a3 * trans**2 + a4 * (n1**2 + n2**2))
    r2 = rot2 + noise[2] * math.sqrt(a1 * n2**2 + a2 * trans**2)
    x, y, th = poses.T
    return np.column_stack([x + d * np.cos(th + r1), y + d * np.sin(th + r1), th + r1 + r2])
# --8<-- [end:motion]


# --8<-- [start:sensor]
def pick_beams(points, max_beams):
    """Same subset as nav2_amcl: every step-th ray, without the rays beyond the maximum range."""
    step = max(1, (len(points) - 1) // (max_beams - 1))
    p = points[::step]
    return p[np.hypot(p[:, 0], p[:, 1]) < R_MAX]


def beam_scores(poses, points, field, z_hit, z_rand, sigma, mount=c3.MOUNT):
    """q[m, i]: score of ray i seen from particle m. points: ray endpoints in laser_frame."""
    x, y, th = (q[:, None] for q in compose(poses.T, mount))
    c, s = np.cos(th), np.sin(th)
    d = field(x + c * points[:, 0] - s * points[:, 1], y + s * points[:, 0] + c * points[:, 1])
    return z_hit * np.exp(-d**2 / (2 * sigma**2)) + z_rand / R_MAX


def likelihood(q, model="nav2"):
    """Weight of each particle: product of the scores, or the sum of cubes used by likelihood_field."""
    if model == "nav2":
        return 1 + np.sum(q**3, axis=1)
    log_w = np.sum(np.log(q), axis=1)
    return np.exp(log_w - log_w.max())
# --8<-- [end:sensor]


# --8<-- [start:resample]
def bin_ids(poses):
    """One integer per particle: the histogram bin (x, y, yaw) it falls into."""
    i = np.floor(poses / BIN).astype(np.int64) + (1 << 19)
    return (i[:, 0] << 40) + (i[:, 1] << 20) + i[:, 2]


NEIGHBOURS = np.array([(a << 40) + (b << 20) + c for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1)])


def kld_limit(k, err, z, n_min, n_max):
    """Particles needed when they occupy k histogram bins. z: standard normal quantile."""
    k = np.asarray(k, float)
    b = 2 / (9 * np.maximum(k - 1, 1))
    n = np.ceil((k - 1) / (2 * err) * (1 - b + np.sqrt(b) * z) ** 3)
    return np.where(k <= 1, n_max, np.clip(n, n_min, n_max)).astype(int)


def resample(poses, w, err, z, n_min, n_max, rng, p_random=0.0, random_pose=None):
    """Draw with probability w until the KLD bound is met; a fraction p_random is drawn from random_pose."""
    pick = np.searchsorted(np.cumsum(w), rng.random(n_max) * np.sum(w), side="right")
    new = poses[pick.clip(0, len(poses) - 1)]
    if p_random > 0:
        lost = rng.random(n_max) < p_random
        new[lost] = random_pose(lost.sum())
    is_new = np.zeros(n_max, int)
    is_new[np.unique(bin_ids(new), return_index=True)[1]] = 1
    k = np.cumsum(is_new)                                       # bins occupied after each draw
    enough = np.arange(1, n_max + 1) > kld_limit(k, err, z, n_min, n_max)
    return new[:np.argmax(enough) + 1] if enough.any() else new


def match_ratio(pose, points, field, tol=0.10):
    """Share of the scan that lands within tol of a wall of the map: near 1 when localized."""
    x, y, th = compose(pose, c3.MOUNT)
    p = points[np.hypot(points[:, 0], points[:, 1]) < R_MAX]
    c, s = np.cos(th), np.sin(th)
    return np.mean(field(x + c * p[:, 0] - s * p[:, 1], y + s * p[:, 0] + c * p[:, 1]) <= tol)


def estimate(poses):
    """Mean pose of the heaviest cluster of adjacent bins."""
    ids, index, count = np.unique(bin_ids(poses), return_inverse=True, return_counts=True)
    label = np.arange(len(ids))
    wanted = ids[:, None] + NEIGHBOURS
    near = np.searchsorted(ids, wanted).clip(0, len(ids) - 1)
    near = np.where(ids[near] == wanted, near, label[:, None])  # empty neighbour: point to itself
    while True:                                                 # spread the smallest label
        new = label[near].min(axis=1)
        if (new == label).all():
            break
        label = new
    weight = np.bincount(label, count)
    p = poses[label[index] == weight.argmax()]
    yaw = math.atan2(np.sin(p[:, 2]).mean(), np.cos(p[:, 2]).mean())
    return p[:, 0].mean(), p[:, 1].mean(), yaw
# --8<-- [end:resample]


# --8<-- [start:filter]
class Amcl:
    def __init__(self, field, pose, std, rng, **config):
        self.cfg, self.field, self.rng = {**CONFIG, **config}, field, rng
        n = self.cfg["n_max"]
        self.poses = (self.uniform(n) if pose is None else
                      np.asarray(pose) + rng.standard_normal((n, 3)) * std)
        self.odom = None                                        # odometry at the last filter update
        self.w_slow = self.w_fast = 0.0
        self.map_to_odom = None

    def uniform(self, n):
        """Random poses over the free cells of the map: global localization and recovery."""
        cell = self.field.free[self.rng.integers(len(self.field.free), size=n)]
        xy = self.field.origin + (cell[:, ::-1] + 0.5) * self.field.res
        return np.column_stack([xy, self.rng.uniform(-np.pi, np.pi, n)])

    def update(self, odom, points):
        """odom: base pose in odom at the scan stamp. points: scan endpoints in laser_frame."""
        c = self.cfg
        if self.odom is not None:
            moved = np.abs(np.subtract(odom, self.odom))
            if max(moved[:2]) <= c["min_d"] and abs(wrap(moved[2])) <= c["min_a"]:
                return False                                    # map -> odom stays the same
            self.poses = sample_motion(self.poses, self.odom, odom, c["alpha"], self.rng)
        self.odom = odom
        w = likelihood(beam_scores(self.poses, pick_beams(points, c["max_beams"]), self.field,
                                   c["z_hit"], c["z_rand"], c["sigma"]), c["model"])
        p_random = 0.0
        if c["a_fast"] > 0:
            avg = w.mean() / len(w)                             # nav2_amcl: also divided by n
            self.w_slow = self.w_slow + c["a_slow"] * (avg - self.w_slow) if self.w_slow else avg
            self.w_fast = self.w_fast + c["a_fast"] * (avg - self.w_fast) if self.w_fast else avg
            p_random = max(0.0, 1 - self.w_fast / self.w_slow)
            if p_random > 0:
                self.w_slow = self.w_fast = 0.0                 # nav2_amcl restarts both averages
        self.poses = resample(self.poses, w, c["err"], c["z"], c["n_min"], c["n_max"], self.rng,
                              p_random, self.uniform)
        self.pose = estimate(self.poses)
        self.map_to_odom = compose(self.pose, invert(odom))
        return True
# --8<-- [end:filter]


# ---- Simulation used for the numbers in the chapter ----

RES = 0.05                       # map resolution [m]
ORIGIN = (-3.025, -2.325)        # puts the walls of ch03 ROOM on cell centres
SHAPE = (100, 141)               # ny, nx
T = 1 / c3.SCAN_HZ
LATENCY = 0.01                   # end of scan -> laptop [s], assumed as in chapter 9
RANGE_NOISE = 0.015              # 1 sigma [m], assumed (no data sheet for the LDS-006)
# One lap (v [m/s], w [rad/s], duration [s]): rounded rectangle, 5 m x 1.7 m, back to the start pose.
STRAIGHT, TURN = 0.25, (0.2, 0.4, math.pi / 2 / 0.4)
LAP = [(STRAIGHT, 0, 2.2 / STRAIGHT), TURN, (STRAIGHT, 0, 0.7 / STRAIGHT), TURN, (STRAIGHT, 0, 3.2 / STRAIGHT),
       TURN, (STRAIGHT, 0, 0.7 / STRAIGHT), TURN, (STRAIGHT, 0, 1.0 / STRAIGHT)]


def grid_map(walls=None):
    """Occupied cells of the walls, shape (ny, nx)."""
    occ = np.zeros(SHAPE, bool)
    for x0, y0, x1, y1 in c3.ROOM if walls is None else walls:
        n = int(max(abs(x1 - x0), abs(y1 - y0)) / RES * 4) + 2
        x, y = np.linspace(x0, x1, n), np.linspace(y0, y1, n)
        occ[np.floor((y - ORIGIN[1]) / RES + 1e-6).astype(int), np.floor((x - ORIGIN[0]) / RES + 1e-6).astype(int)] = 1
    return occ


class Drive:
    """True path of `laps` laps and its odometry. v_err, w_err: relative scale errors of /odom."""

    def __init__(self, laps=2, v_err=0.02, w_err=0.03, noise=0.0, seed=0, segments=LAP):
        rng = np.random.default_rng(seed)
        dt = 1 / c3.ODOM_HZ
        cmd = np.concatenate([np.tile(s[:2], (round(s[2] / dt), 1)) * s[2] / (round(s[2] / dt) * dt)
                              for s in list(segments) * laps] + [np.zeros((30, 2))])
        self.t = dt * np.arange(len(cmd) + 1)
        self.true, self.odom = np.zeros((2, len(cmd) + 1, 3))
        scale = np.array([1 + v_err, 1 + w_err]) * (1 + noise * rng.standard_normal((len(cmd), 2)))
        for k, u in enumerate(cmd):
            self.true[k + 1] = compose(self.true[k], c3.twist_motion(*u, dt))
            self.odom[k + 1] = compose(self.odom[k], c3.twist_motion(*(u * scale[k]), dt))

    def true_at(self, t):
        return c3.interpolate(t, self.t, self.true)

    def odom_at(self, t):
        return c3.interpolate(t, self.t, self.odom)


def scans(drive, stamp="deskewed", seed=0, crowd=0.0):
    """Yield (stamp, ranges as points in laser_frame) for every revolution of the drive.

    stamp: "deskewed" (chapter 9, middle of the scan), "start" (repo A, clock synchronised) or
    "receive" (repo A, clock not synchronised). crowd: share of the rays blocked by people who are not
    on the map (three groups standing 0.6 to 1.5 m away, moving every 2 s).
    """
    rng = np.random.default_rng(seed)
    for k in range(int((drive.t[-1] - LATENCY) / T) - 1):
        t0 = k * T
        t, _, p = c3.true_scan(drive.true_at, t0, T)
        r = np.hypot(p[:, 0], p[:, 1])
        if crowd:
            who = np.random.default_rng((seed, int(t0 / 2)))
            for a, near in zip(who.integers(0, len(r), 3), who.uniform(0.6, 1.5, 3)):
                blocked = (a + np.arange(round(crowd * len(r) / 3))) % len(r)
                p[blocked] *= np.minimum(near / r[blocked], 1)[:, None]
            r = np.hypot(p[:, 0], p[:, 1])
        p = p * ((r + RANGE_NOISE * rng.standard_normal(len(r))) / r)[:, None]
        if stamp == "deskewed":
            yield t0 + T / 2, c3.deskew(p, t, t0 + T / 2, drive.odom_at)
        else:
            yield (t0 if stamp == "start" else t0 + T + LATENCY), p


def error(a, b):
    """(position [m], heading [rad]) error of pose a against b."""
    return math.hypot(a[0] - b[0], a[1] - b[1]), abs(wrap(a[2] - b[2]))


CIRCLE = [(0.2, 0.4, 2 * math.pi / 0.4)]            # radius 0.5 m, 15.7 s: short drive after a start


def track(drive=None, stamp="deskewed", seed=0, start=(0.0, 0.0, 0.0), std=(0.0, 0.0, 0.0),
          placed=(0.0, 0.0, 0.0), walls=None, kidnap=None, crowd=0.0, **config):
    """Run the filter along a drive. One row per scan: t, position error, heading error, particles, match ratio.

    The pose is read just before the filter sees the scan, i.e. as the last map -> odom extrapolated by /odom.
    drive: arguments of Drive. start, std: initial guess given to the filter (None: anywhere on the map).
    placed: where the robot really starts. kidnap: (time, pose): from that time on the true path and the
    scans continue from another place.
    """
    drive = Drive(**(drive or {}))
    drive.true = np.column_stack(compose(placed, tuple(drive.true.T)))
    if kidnap:                                       # moved by hand: the wheels do not turn
        k = np.searchsorted(drive.t, kidnap[0])
        rel = compose(invert(drive.true[k]), tuple(drive.true[k:].T))
        drive.true[k:] = np.column_stack(compose(kidnap[1], rel))
    pf = Amcl(Field(grid_map(walls), RES, ORIGIN), start, std, np.random.default_rng(1000 + seed), **config)
    rows = []
    for t, points in scans(drive, stamp, seed, crowd):
        odom, true = drive.odom_at(t), drive.true_at(t)
        if pf.map_to_odom is not None:
            guess = compose(pf.map_to_odom, odom)
            rows.append((t, *error(guess, true), len(pf.poses), match_ratio(guess, points, pf.field)))
        pf.update(odom, points)
    return np.array(rows)


def run_many(jobs, seeds=8):
    """jobs: {name: kwargs of track}. Returns {name: [rows of each seed]}; seeds run in parallel."""
    with ProcessPoolExecutor() as pool:
        out = {name: [pool.submit(track, **kw, seed=s) for s in range(seeds)] for name, kw in jobs.items()}
        return {name: [f.result() for f in fs] for name, fs in out.items()}


def settle_time(rows, tol=0.10, tol_yaw=math.radians(5)):
    """Time after which the error stays inside the tolerance until the end; inf if it never does."""
    bad = np.nonzero((rows[:, 1] > tol) | (rows[:, 2] > tol_yaw))[0]
    if len(bad) == 0:
        return rows[0, 0]
    return np.inf if bad[-1] == len(rows) - 1 else rows[bad[-1] + 1, 0]


def show_tracking(results, skip=20):
    for name, runs in results.items():
        r = np.concatenate([x[skip:] for x in runs])
        rms = [math.sqrt(np.mean(r[:, c] ** 2)) for c in (1, 2)]
        print(f"    {name:34s} rms {1e3 * rms[0]:5.1f} mm {math.degrees(rms[1]):5.2f} deg, "
              f"max {1e3 * r[:, 1].max():6.1f} mm, {r[:, 3].mean():4.0f} particles, match {np.median(r[:, 4]):.2f}")


def show_start(results):
    for name, runs in results.items():
        t, e = np.array([settle_time(x) for x in runs]), np.array([x[-1, 1] for x in runs])
        done = f"{np.median(t[np.isfinite(t)]):5.1f} s" if np.isfinite(t).any() else "    -"
        print(f"    {name:34s} localized {np.isfinite(t).sum():2d}/{len(t)}, median time {done}, "
              f"worst final error {e.max():.2f} m, match {np.median([x[-1, 4] for x in runs]):.2f}")


def main():
    rng = np.random.default_rng(0)
    field = Field(grid_map(), RES, ORIGIN)

    print("4.3 motion model")
    old, new = (0.0, 0.0, 0.0), (0.1, 0.004, 0.08)
    p = sample_motion(np.zeros((400000, 3)), old, new, CONFIG["alpha"], rng)
    print(f"  mean {p.mean(0).round(4)}, std {p.std(0).round(4)}")
    for d in (0.05, 0.10, 0.25):
        print(f"  alpha 0.2, 1 m in steps of {d} m: sigma {math.sqrt(0.2 * d * 1.0) * 1e3:.0f} mm; "
              f"half turn in steps of 0.15 rad: {math.degrees(math.sqrt(0.2 * 0.15 * math.pi)):.1f} deg")

    print("4.3 sensor model")
    pose = np.array([[1.0, 0.5, math.radians(30)]])
    ray = np.array([[0.0, 2.0]])                                # 2 m at 90 deg
    x, y, _ = compose(compose(pose[0], c3.MOUNT), (0.0, 2.0, 0.0))
    q = beam_scores(pose, ray, field, 0.5, 0.5, 0.2)[0, 0]
    print(f"  one ray: endpoint ({x:.4f}, {y:.4f}), distance {field(np.array([x]), np.array([y]))[0]:.3f} m, "
          f"q {q:.4f}, q^3 {q**3:.4f}")
    lo, hi = 0.5 / R_MAX, 0.5 + 0.5 / R_MAX
    print(f"  q in [{lo:.4f}, {hi:.4f}]; 60 rays: nav2 weight in [{1 + 60 * lo**3:.3f}, {1 + 60 * hi**3:.3f}], "
          f"ratio {(1 + 60 * hi**3) / (1 + 60 * lo**3):.1f}; product ratio {(hi / lo)**60:.1e}")
    _, _, scan = c3.true_scan(lambda t: np.zeros((3,) + np.shape(t)), 0.0, T)
    off = np.array([(0, 0, 0), (0.05, 0, 0), (0.1, 0, 0), (0.3, 0, 0), (0, 0, math.radians(2)), (0, 0, math.radians(5)),
                    (1.0, 0.4, math.pi)])
    s = beam_scores(off, pick_beams(scan, 60), field, 0.5, 0.5, 0.2)
    for name in ("nav2", "product"):
        w = likelihood(s, name)
        print(f"  weight relative to the true pose, {name}: " + ", ".join(f"{v:.3g}" for v in w / w[0]))
    print("    offsets: 5 cm, 10 cm, 30 cm, 2 deg, 5 deg, the room turned by 180 deg")
    print("  match ratio: " + ", ".join(f"{match_ratio(o, scan, field):.2f}" for o in off))

    print("4.3 KLD-sampling")
    phi = lambda z: 0.5 * (1 + math.erf(z / math.sqrt(2)))                                  # noqa: E731
    print(f"  pf_z = 0.99 means a probability of {phi(0.99):.1%}; 99 % needs z = 2.326")
    for k in (2, 10, 43, 50, 100, 181):
        n1, n2 = (int(kld_limit(k, 0.05, z, 1, 10**6)) for z in (0.99, 2.326))
        print(f"  k = {k}: n = {n1} (z = 0.99), {n2} (z = 2.326)")
    ks = np.arange(2, 400)
    print(f"  min_particles rules up to k = {ks[kld_limit(ks, .05, .99, 1, 10**6) <= 500].max()}, "
          f"max_particles from k = {ks[kld_limit(ks, .05, .99, 1, 10**6) >= 2000].min()}")
    for z in (0.99, 2.326):
        n = int(kld_limit(50, 0.05, z, 1, 10**6))
        f = rng.multinomial(n, np.full(50, 1 / 50), size=20000) / n
        kl = np.sum(np.where(f > 0, f * np.log(np.maximum(f, 1e-300) * 50), 0), axis=1)
        print(f"  k = 50, n = {n}: KL <= 0.05 in {np.mean(kl <= 0.05):.1%} of 20000 draws")
    print(f"  500 equal particles resampled at 4.8 Hz for 60 s without motion: variance x {(1 - 1 / 500)**288:.2f}")

    print("4.3 pose and map -> odom")
    est, odom = (2.10, 0.90, math.radians(95)), (2.05, 0.80, math.radians(92))
    mo = compose(est, invert(odom))
    print(f"  map -> odom ({mo[0]:.4f}, {mo[1]:.4f}, {math.degrees(mo[2]):.2f} deg)")

    d = Drive()
    e = compose(invert(tuple(d.true[-1])), tuple(d.odom[-1]))
    print(f"4.6 simulated drive: {d.t[-1]:.1f} s, {np.sum(np.hypot(*np.diff(d.true[:, :2], axis=0).T)):.1f} m; "
          f"odometry alone ends {math.hypot(*e[:2]):.2f} m and {math.degrees(wrap(e[2])):.1f} deg off")
    wall = [(s if not s[0] == s[2] == 3.5 else (3.1, s[1], 3.1, s[3])) for s in c3.ROOM]     # stale map
    tuned = dict(n_min=2000, sigma=0.1)
    show_tracking(run_many({
        "repo A, de-skewed scan": {}, "repo A, stamp = start": dict(stamp="start"),
        "repo A, stamp = receive": dict(stamp="receive"),
        "stamp = start, yaw rate -3 %": dict(stamp="start", drive=dict(w_err=-0.03)),
        "stamp = receive, yaw rate -3 %": dict(stamp="receive", drive=dict(w_err=-0.03)),
        "alpha 0.002": dict(alpha=(0.002,) * 4), "alpha 0.02": dict(alpha=(0.02,) * 4),
        "alpha 0.5": dict(alpha=(0.5,) * 4),
        "100 to 2000 particles": dict(n_min=100), "2000 particles": dict(n_min=2000), "sigma 0.1": dict(sigma=0.1),
        "pf_z 2.33": dict(z=2.33), "update every 0.25 m, 0.2 rad": dict(min_d=0.25, min_a=0.2),
        "2000 particles, sigma 0.1": tuned, "product": dict(model="product"),
        "60 % of rays blocked": dict(crowd=0.6), "60 % blocked, product": dict(crowd=0.6, model="product"),
        "60 % blocked, 2000, sigma 0.1": dict(crowd=0.6, **tuned),
        "box missing from the map": dict(walls=c3.ROOM[:4]),
        "wall moved 0.4 m": dict(walls=wall), "wall moved 0.4 m, product": dict(walls=wall, model="product"),
    }, seeds=6))

    print("4.6 wrong start, one 15.7 s circle")
    short, jobs = dict(laps=1, segments=CIRCLE), {}
    for x, y, a in ((0.1, 0.05, 5), (0.3, 0.2, 15), (0.5, -0.3, 0), (0, 0, 60), (0, 0, 90)):
        for name, std in (("point", (0, 0, 0)), ("RViz", INIT_STD)):
            jobs[f"off by ({x}, {y}) m {a} deg, {name}"] = dict(drive=short, placed=(x, y, math.radians(a)), std=std)
    show_start(run_many(jobs, seeds=12))

    print("4.6 unknown start, two circles")
    show_start(run_many({f"n_max {n}": dict(drive=dict(laps=2, segments=CIRCLE), start=None, n_max=n)
                         for n in (500, 2000, 10000)}, seeds=20))

    print("4.6 moved by hand after 16 s, four circles")
    moved = dict(drive=dict(laps=4, segments=CIRCLE), kidnap=(16.0, (-1.2, 1.0, 2.0)))
    show_start(run_many({
        "recovery off (repo A)": moved, "0.001 / 0.1": dict(a_slow=0.001, a_fast=0.1, **moved),
        "0.001 / 0.1, 2000 particles": dict(a_slow=0.001, a_fast=0.1, n_min=2000, **moved),
        "0.05 / 0.5, 2000 particles": dict(a_slow=0.05, a_fast=0.5, n_min=2000, **moved),
    }, seeds=16))


if __name__ == "__main__":
    main()
