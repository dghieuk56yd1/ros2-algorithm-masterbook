#!/usr/bin/env python3
"""Lesson 12.5: importance sampling, resampling, beam model and Monte Carlo localization.

Run from the repo root to print every number used in the section (about 80 s on 4 cores):
    python3 docs/scripts/particle_filter_mcl.py
    python3 docs/scripts/particle_filter_mcl.py ess      # one part: ess resample kld beam fit kidnap cost
Units are SI (m, rad, s). Poses are (x, y, yaw) of base_footprint in `map`. Requires numpy.
The map, the drive and the KLD bound come from amcl_localization.py, the room and the LiDAR from lidar_scan.py.
"""
import math
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import lidar_scan as c3  # noqa: E402
import amcl_localization as c4  # noqa: E402

GOLDEN = (math.sqrt(5) - 1) / 2


# --8<-- [start:ess]
def normalize(log_w):
    """Weights that sum to 1 from log weights, without underflow."""
    w = np.exp(log_w - np.max(log_w))
    return w / w.sum()


def n_eff(w):
    """Effective number of particles of normalized weights: 1 (one particle rules) to n (all equal)."""
    return 1 / np.sum(np.square(w))


def gaussian_ess(rho, dim, offset=0.0):
    """Limit of n_eff / n: prior N(0, sp^2 I), likelihood N(z; x, sm^2 I), rho = sp / sm.

    offset: distance between z and the prior mean, in units of sm.
    """
    a, b = 1 + rho**2, 1 + 2 * rho**2
    return (math.sqrt(b) / a) ** dim * math.exp(-offset**2 * (1 / a - 1 / b))
# --8<-- [end:ess]


# --8<-- [start:resample]
def draw(w, u):
    """Particle indices for the numbers u in [0, 1): particle i owns an interval of length w[i]."""
    return np.searchsorted(np.cumsum(w), u, side="right").clip(0, len(w) - 1)


def multinomial(w, n, rng):
    return draw(w, rng.random(n))                               # n independent numbers: nav2_amcl


def systematic(w, n, rng):
    return draw(w, (rng.random() + np.arange(n)) / n)           # one number, then a comb of step 1/n


def golden(w, n, rng):
    return draw(w, (rng.random() + GOLDEN * np.arange(n)) % 1)  # even for every n: fits KLD-sampling
# --8<-- [end:resample]


# --8<-- [start:beam]
def cast(field, x, y, a, r_max=c4.R_MAX):
    """Expected range from (x, y) along the angles a: jump by the distance to the nearest wall."""
    r, cos, sin = np.zeros(np.shape(a)), np.cos(a), np.sin(a)
    for _ in range(200):
        d = field(x + r * cos, y + r * sin)
        go = (d > 0) & (r < r_max)
        if not go.any():
            break
        # d goes from cell centre to cell centre: 1.5 cells of margin, so that no wall is jumped over
        r = np.where(go, r + np.maximum(d - 1.5 * field.res, field.res / 2), r)
    return np.minimum(r, r_max)


def beam_parts(z, z_exp, sigma, lam, r_max=c4.R_MAX):
    """The four parts of p(z | z_exp): hit, short, random [1/m] and max (a probability). Each sums to 1."""
    phi = lambda t: 0.5 * (1 + np.vectorize(math.erf)(t / math.sqrt(2)))                     # noqa: E731
    inside = z < r_max
    hit = np.exp(-(z - z_exp) ** 2 / (2 * sigma**2)) / (sigma * math.sqrt(2 * math.pi))
    hit = inside * hit / (phi((r_max - z_exp) / sigma) - phi(-z_exp / sigma))
    short = (z <= z_exp) * lam * np.exp(-lam * z) / -np.expm1(-lam * z_exp)
    return np.stack([hit, short, 1.0 * ~inside, inside / r_max])


def fit_beam(z, z_exp, steps=50, w=(0.25, 0.25, 0.25, 0.25), sigma=0.2, lam=1.0, truncated=True):
    """Mixture weights, sigma and lambda from ranges measured at known poses (EM).

    truncated=False: the usual textbook step for lambda, which forgets that short readings end at z_exp.
    """
    w = np.array(w)
    for _ in range(steps):
        p = w[:, None] * beam_parts(z, z_exp, sigma, lam)
        e = p / p.sum(axis=0)                                   # E: who made this ray?
        w = e.mean(axis=1)                                      # M: weighted averages
        sigma = math.sqrt(np.sum(e[0] * (z - z_exp) ** 2) / e[0].sum())
        lam = e[1].sum() / np.sum(e[1] * z)
        if truncated:                                           # root of the slope, which falls with lambda
            lo, hi = 1e-3, 1e3
            for _ in range(60):
                lam = math.sqrt(lo * hi)
                slope = np.sum(e[1] * (1 / lam - z - z_exp / np.expm1(np.minimum(lam * z_exp, 700))))
                lo, hi = (lam, hi) if slope > 0 else (lo, lam)
    return w, sigma, lam
# --8<-- [end:beam]


# --8<-- [start:mcl]
class Mcl:
    """Monte Carlo localization with log weights, tempering, selective resampling and random injection."""

    def __init__(self, field, pose, std, rng, n=2000, sigma=0.1, z_hit=0.5, z_rand=0.5, tau=10.0,
                 a_slow=0.0, a_fast=0.0, p_max=0.3, nu=1.0, alpha=(0.2,) * 4, n_beams=60, selective=0.5):
        self.field, self.rng, self.n = field, rng, n
        self.sensor = dict(z_hit=z_hit, z_rand=z_rand, sigma=sigma)
        self.tau, self.a_slow, self.a_fast, self.alpha = tau, a_slow, a_fast, alpha
        self.p_max, self.nu, self.n_beams, self.selective = p_max, nu, n_beams, selective
        self.poses = self.uniform(n) if pose is None else np.asarray(pose) + rng.standard_normal((n, 3)) * std
        self.log_w = np.full(n, -math.log(n))
        self.odom, self.map_to_odom, self.slow, self.fast, self.p_random = None, None, 0.0, 0.0, 0.0

    uniform = c4.Amcl.uniform                                   # random poses over the free cells

    def update(self, odom, points):
        if self.odom is not None:
            moved = np.abs(np.subtract(odom, self.odom))
            if max(moved[:2]) <= 0.10 and abs(c4.wrap(moved[2])) <= 0.15:
                return False
            self.poses = c4.sample_motion(self.poses, self.odom, odom, self.alpha, self.rng)
        self.odom = odom
        q = c4.beam_scores(self.poses, c4.pick_beams(points, self.n_beams), self.field, **self.sensor)
        log_w = self.log_w + np.log(q).sum(axis=1) / self.tau   # tempering: rays are not independent
        top = log_w.max()
        avg = math.exp(top) * np.exp(log_w - top).sum()         # estimate of p(z | past), for any n
        w = np.exp(log_w - top)
        w /= w.sum()
        if self.a_fast > 0:
            self.slow += (self.a_slow if self.slow else 1) * (avg - self.slow)
            self.fast += (self.a_fast if self.fast else 1) * (avg - self.fast)
            self.p_random = min(self.p_max, max(0.0, 1 - self.nu * self.fast / self.slow))
        picked = self.poses[systematic(w, self.n, self.rng)]
        self.pose = c4.estimate(picked)
        if n_eff(w) < self.selective * self.n or self.p_random > 0:
            lost = self.rng.random(self.n) < self.p_random
            picked[lost] = self.uniform(lost.sum())
            self.poses, w = picked, np.full(self.n, 1 / self.n)
        self.log_w = np.log(np.maximum(w, 1e-300))
        self.map_to_odom = c3.compose(self.pose, c3.invert(odom))
        return True
# --8<-- [end:mcl]


def track(seed=0, drive=None, start=(0.0, 0.0, 0.0), std=(0.0, 0.0, 0.0), kidnap=None, crowd=0.0, **config):
    """Same experiment and same rows as amcl_localization.track, with the filter of this file."""
    drive = c4.Drive(**(drive or {}))
    if kidnap:
        k = np.searchsorted(drive.t, kidnap[0])
        rel = c3.compose(c3.invert(drive.true[k]), tuple(drive.true[k:].T))
        drive.true[k:] = np.column_stack(c3.compose(kidnap[1], rel))
    pf = Mcl(c4.Field(c4.grid_map(), c4.RES, c4.ORIGIN), start, std, np.random.default_rng(1000 + seed), **config)
    rows = []
    for t, points in c4.scans(drive, "deskewed", seed, crowd):
        odom, true = drive.odom_at(t), drive.true_at(t)
        if pf.map_to_odom is not None:
            guess = c3.compose(pf.map_to_odom, odom)
            rows.append((t, *c4.error(guess, true), pf.p_random, c4.match_ratio(guess, points, pf.field)))
        pf.update(odom, points)
    return np.array(rows)


# --8<-- [start:injection]
def injection_step(b, ratio, nu=1.0, p_max=1.0, basin=0.0):
    """One update of the share b of particles at the true place, ratio = likelihood there / elsewhere.

    Assumes that the slow average still remembers the healthy level and the fast one has no lag.
    """
    avg = (1 + b * (ratio - 1)) / ratio                         # fast / slow
    p = min(p_max, max(0.0, 1 - nu * avg))
    return (1 - p) * b / avg + p * basin, p
# --8<-- [end:injection]


def show_ess():
    print("12.5 importance sampling")
    rng = np.random.default_rng(0)
    for dim in (1, 2, 3, 6):
        row = []
        for rho in (1, 3, 10):
            x = rho * rng.standard_normal((400000, dim))
            w = normalize(-0.5 * np.sum(x**2, axis=1))
            row.append(f"rho {rho}: {gaussian_ess(rho, dim):.2e} (measured {n_eff(w) / len(w):.2e}), "
                       f"n for 100 effective {100 / gaussian_ess(rho, dim):.3g}")
        print(f"  dim {dim}: " + "; ".join(row))
    print(f"  measurement 3 sigma_m off, rho 3, dim 1: {gaussian_ess(3, 1, 3):.3f}")
    w = np.array([0.02, 0.36, 0.40, 0.18, 0.04])
    print(f"  weights {w}: n_eff {n_eff(w):.2f}")
    # no resampling: random walk (sigma 0.1) measured with sigma 0.1
    n, steps = 1000, 30
    truth, x, log_w, out = 0.0, np.zeros(n), np.zeros(n), []
    for k in range(steps):
        truth += 0.1 * rng.standard_normal()
        x += 0.1 * rng.standard_normal(n)
        log_w -= (truth + 0.1 * rng.standard_normal() - x) ** 2 / (2 * 0.1**2)
        out.append(n_eff(normalize(log_w)))
    print("  1000 particles never resampled, n_eff after 1, 5, 10, 20, 30 steps: "
          + ", ".join(f"{out[k - 1]:.0f}" for k in (1, 5, 10, 20, 30)))


def lineages(method, n=500, steps=300, seed=0):
    """How many of the first n particles still have descendants when all weights stay equal."""
    rng, who, w, out = np.random.default_rng(seed), np.arange(n), np.full(n, 1 / n), []
    for _ in range(steps):
        who = who[method(w, n, rng)]
        out.append(len(np.unique(who)))
    return np.array(out)


def show_resample():
    print("12.5 resampling")
    w = np.array([0.02, 0.36, 0.40, 0.18, 0.04])
    print(f"  comb with r = 0.5: {np.bincount(draw(w, (0.5 + np.arange(5)) / 5), minlength=5)}")
    rng = np.random.default_rng(1)
    w = normalize(-0.5 * np.square(3 * rng.standard_normal(300)))
    x = rng.standard_normal(300)
    for name, method in (("multinomial", multinomial), ("systematic", systematic), ("golden", golden)):
        for n in (300, 211):
            count = np.array([np.bincount(method(w, n, rng), minlength=300) for _ in range(4000)])
            print(f"  {name:12s} n = {n}: worst bias {np.abs(count.mean(0) - n * w).max():.3f}, "
                  f"sum of var(N_i) {count.var(0).sum():6.1f}, rms error of the mean {np.std(count @ x / n - w @ x):.4f}, "
                  f"largest |N_i - n w_i| {np.abs(count - n * w).max():.2f}")
    m = np.mean([lineages(multinomial, seed=s) for s in range(20)], axis=0)
    print("  500 particles standing still, ancestors left after 1, 10, 50, 300 resamplings: "
          + ", ".join(f"{m[t - 1]:.0f} (2n/(2+t) = {1000 / (2 + t):.0f})" for t in (1, 10, 50, 300))
          + f"; systematic {lineages(systematic)[-1]}")


def show_kld():
    print("12.5 KLD bound")
    rng = np.random.default_rng(2)
    k, eps = 50, 0.05
    p = rng.dirichlet(np.full(k, 5.0))
    for z, name in ((0.99, "0.99"), (2.326, "2.326")):
        n = int(c4.kld_limit(k, eps, z, 1, 10**6))
        f = rng.multinomial(n, p, size=20000) / n
        kl = np.sum(np.where(f > 0, f * np.log(np.maximum(f, 1e-300) / p), 0), axis=1)
        print(f"  k = {k}, z = {name}: n = {n}, mean KL {kl.mean():.4f}, (k-1)/(2n) = {(k - 1) / (2 * n):.4f}, "
              f"KL <= {eps} in {np.mean(kl <= eps):.1%}")
    for nu in (1, 5, 49):
        x = (rng.chisquare(nu, 400000) / nu) ** (1 / 3)
        print(f"  (chi2_{nu} / {nu})^(1/3): mean {x.mean():.4f} (1 - 2/(9 nu) = {1 - 2 / (9 * nu):.4f}), "
              f"var {x.var():.4f} (2/(9 nu) = {2 / (9 * nu):.4f}), "
              f"skewness {np.mean((x - x.mean())**3) / x.std()**3:+.3f}, before the cube root {math.sqrt(8 / nu):.3f}")


def show_beam():
    print("12.5 beam model against likelihood field")
    w, sigma, lam = np.array([0.80, 0.10, 0.02, 0.08]), 0.05, 1.0
    for name, z_exp in (("A, wall at 2 m", 2.0), ("B, partition at 1 m, wall at 2 m", 1.0)):
        p = beam_parts(np.array([2.0]), np.array([z_exp]), sigma, lam)[:, 0]
        print(f"  {name}: parts {p.round(4)}, p = {w @ p:.4f} 1/m")
    p = beam_parts(np.array([1.2]), np.array([2.0]), sigma, lam)[:, 0]
    print(f"  person at 1.2 m in front of the wall at 2 m: parts {p.round(4)}, p = {w @ p:.4f} 1/m")
    field = c4.Field(c4.grid_map(), c4.RES, c4.ORIGIN)
    rng = np.random.default_rng(3)
    x, y, a = rng.uniform(-2.3, 1.4, 20000), rng.uniform(-1.6, 2.0, 20000), rng.uniform(-np.pi, np.pi, 20000)
    e = cast(field, x, y, a) - c3.raycast(x, y, a)
    print(f"  ray casting on the grid against exact walls: median {np.median(e) * 1e3:.1f} mm, "
          f"{np.mean(np.abs(e) < 0.1):.1%} within 100 mm")
    _, _, scan = c3.true_scan(lambda t: np.zeros((3,) + np.shape(t)), 0.0, c4.T)
    pts = c4.pick_beams(scan, 60)
    z, bearing = np.hypot(*pts.T), np.arctan2(pts[:, 1], pts[:, 0])
    shift = np.arange(-0.5, 0.5005, 0.002)
    log_f = np.log(c4.beam_scores(np.column_stack([shift, 0 * shift, 0 * shift]), pts, field, 0.5, 0.5, 0.1)).sum(1)
    log_b = np.array([np.log(w @ beam_parts(z, cast(field, s + c3.MOUNT[0], 0.0, bearing), 0.05, lam)).sum()
                      for s in shift])
    for name, f in (("likelihood field", log_f), ("beam model", log_b)):
        peaks = np.sum((f[1:-1] > f[:-2]) & (f[1:-1] >= f[2:]))
        print(f"  shift by -0.5 to 0.5 m, {name}: {peaks} local maxima, largest step between 2 mm "
              f"{np.abs(np.diff(f)).max():.1f}, total up and down {np.abs(np.diff(f)).sum():.0f}, "
              f"range {f.max() - f.min():.0f}, best at {shift[f.argmax()] * 1e3:.0f} mm")


def show_fit(n=20000):
    print("12.5 beam parameters by EM")
    rng = np.random.default_rng(4)
    x, y, a = rng.uniform(-2.3, 1.4, n), rng.uniform(-1.6, 2.0, n), rng.uniform(-np.pi, np.pi, n)
    z_exp = c3.raycast(x, y, a)
    w, sigma, lam = np.array([0.75, 0.12, 0.03, 0.10]), 0.03, 0.8
    kind = rng.choice(4, n, p=w)
    z = np.choose(kind, [z_exp + sigma * rng.standard_normal(n),
                         -np.log(1 - rng.random(n) * -np.expm1(-lam * z_exp)) / lam,
                         np.full(n, c4.R_MAX), c4.R_MAX * rng.random(n)])
    for steps, truncated in ((1, True), (5, True), (50, True), (50, False)):
        wf, sf, lf = fit_beam(z, z_exp, steps, truncated=truncated)
        print(f"  {steps:2d} steps{'' if truncated else ', truncation ignored'}: weights {wf.round(3)}, sigma {sf * 1e3:.1f} mm, lambda {lf:.2f} 1/m")
    print(f"  true    : weights {w}, sigma {sigma * 1e3:.1f} mm, lambda {lam:.2f} 1/m")


MOVED = dict(drive=dict(laps=4, segments=c4.CIRCLE), kidnap=(16.0, (-1.2, 1.0, 2.0)))
RECOVERY = {"off": {}, "nu 1, no cap": dict(nu=1.0, p_max=1.0), "nu 2, no cap": dict(nu=2.0, p_max=1.0),
            "nu 1, cap 0.5": dict(nu=1.0, p_max=0.5), "nu 2, cap 0.5": dict(nu=2.0, p_max=0.5)}


def show_kidnap(seeds=16):
    print("12.5 tempering: two laps, particles 2000, sigma 0.1")
    jobs = {(tau, crowd): dict(tau=tau, crowd=crowd) for tau in (1.0, 10.0, 30.0) for crowd in (0.0, 0.6)}
    jobs |= {("moved", k): dict(**MOVED, **(dict(a_slow=0.001, a_fast=0.1, **v) if v else {}))
             for k, v in RECOVERY.items()}
    jobs |= {("crowd", k): dict(crowd=0.6, **(dict(a_slow=0.001, a_fast=0.1, **v) if v else {}))
             for k, v in RECOVERY.items()}
    with ProcessPoolExecutor() as pool:
        runs = {k: [pool.submit(track, seed=s, **v) for s in range(seeds if k[0] == "moved" else 6)]
                for k, v in jobs.items()}
        runs = {k: [f.result() for f in v] for k, v in runs.items()}
    rms = lambda rs: 1e3 * math.sqrt(np.mean(np.concatenate([r[20:, 1] for r in rs]) ** 2))  # noqa: E731
    top = lambda rs: 1e3 * max(r[20:, 1].max() for r in rs)                                 # noqa: E731
    for tau in (1.0, 10.0, 30.0):
        print(f"  tau {tau:4.0f}: rms {rms(runs[tau, 0.0]):5.1f} mm, max {top(runs[tau, 0.0]):4.0f}; "
              f"60 % of the rays blocked: rms {rms(runs[tau, 0.6]):5.1f} mm, max {top(runs[tau, 0.6]):4.0f}")
    print("12.5 kidnapped robot, a_slow 0.001, a_fast 0.1")
    for k in RECOVERY:
        t = np.array([c4.settle_time(r) for r in runs["moved", k]]) - 16
        print(f"  {k:14s} found {np.isfinite(t).sum():2d}/{len(t)}, median "
              f"{np.median(t[np.isfinite(t)]) if np.isfinite(t).any() else math.inf:4.1f} s; "
              f"60 % of the rays blocked: rms {rms(runs['crowd', k]):6.1f} mm, "
              f"injected {np.mean(np.concatenate([r[:, 3] for r in runs['crowd', k]])):.1%}")
    print("  share of particles at the true place, likelihood ratio 20, one of 2000 to start with")
    for name, kw in (("nu 1, no cap", {}), ("nu 2, no cap", dict(nu=2.0)), ("nu 1, cap 0.5", dict(p_max=0.5))):
        b, out = 1 / 2000, []
        for _ in range(12):
            b, p = injection_step(b, 20.0, **kw)
            out.append(b)
        print(f"    {name}: " + ", ".join(f"{v:.4f}" for v in out[::2]) + f", last p {p:.2f}")
    free = c4.Field(c4.grid_map(), c4.RES, c4.ORIGIN).free
    area = len(free) * c4.RES**2
    basin = math.pi * 0.25**2 / area * 20 / 360
    print(f"  free area {area:.1f} m2, basin 0.25 m and 10 deg: {basin:.2e}, "
          f"injections for 95 %: {math.log(20) / basin:.0f}")


def show_cost(n=2000):
    print(f"12.5 cost of one update, {n} particles, 60 rays")
    field, rng = c4.Field(c4.grid_map(), c4.RES, c4.ORIGIN), np.random.default_rng(5)
    poses = rng.standard_normal((n, 3)) * 0.1
    _, _, scan = c3.true_scan(lambda t: np.zeros((3,) + np.shape(t)), 0.0, c4.T)
    pts = c4.pick_beams(scan, 60)
    z, bearing = np.hypot(*pts.T), np.arctan2(pts[:, 1], pts[:, 0])
    lx, ly, lth = (q[:, None] for q in c3.compose(poses.T, c3.MOUNT))
    w = normalize(rng.standard_normal(n))
    calls = [0]
    count = lambda x, y: (calls.__setitem__(0, calls[0] + 1), field(x, y))[1]                # noqa: E731
    count.res = field.res
    cast(count, lx, ly, lth + bearing)
    for name, f in (("likelihood field", lambda: np.log(c4.beam_scores(poses, pts, field, .5, .5, .1)).sum(1)),
                    ("ray casting", lambda: cast(field, lx, ly, lth + bearing)),
                    ("systematic", lambda: systematic(w, n, rng)), ("multinomial", lambda: multinomial(w, n, rng)),
                    ("cluster estimate", lambda: c4.estimate(poses))):
        best = min(_time(f) for _ in range(7))
        print(f"  {name:18s} {best * 1e3:7.2f} ms")
    print(f"  ray casting looks up the table {calls[0]} times per ray at most, the field once")
    print(f"  float32: particles {n * 16} B, distance table {field.dist.size} cells")


def _time(f):
    t = time.perf_counter()
    f()
    return time.perf_counter() - t


PARTS = dict(ess=show_ess, resample=show_resample, kld=show_kld, beam=show_beam, fit=show_fit, kidnap=show_kidnap,
             cost=show_cost)

if __name__ == "__main__":
    for part in sys.argv[1:] or PARTS:
        PARTS[part]()
