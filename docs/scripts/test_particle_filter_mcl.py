"""Tests for lesson 12.5 (particle filter, MCL). numpy only."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parent))
import lidar_scan as c3  # noqa: E402
import amcl_localization as c4  # noqa: E402
import particle_filter_mcl as p  # noqa: E402

FIELD = c4.Field(c4.grid_map(), c4.RES, c4.ORIGIN)


# ------------------------------------------------------------------ importance sampling
@pytest.mark.parametrize("rho,dim,offset", [(1, 1, 0), (3, 1, 0), (3, 3, 0), (3, 1, 3), (0.5, 2, 1)])
def test_effective_share_of_gaussian_weights(rho, dim, offset):
    x = rho * np.random.default_rng(0).standard_normal((400000, dim))
    x[:, 0] -= offset
    w = p.normalize(-0.5 * np.sum(x**2, axis=1))
    assert p.n_eff(w) / len(w) == pytest.approx(p.gaussian_ess(rho, dim, offset), rel=0.03)


def test_n_eff_limits():
    assert p.n_eff(np.full(50, 1 / 50)) == pytest.approx(50)
    assert p.n_eff(p.normalize(np.array([0.0, -900.0, -900.0]))) == pytest.approx(1)


def test_optimal_proposal_gives_equal_weights():
    """Linear Gaussian case, same parent: weights do not depend on the draw."""
    rng, xp, q, r, z = np.random.default_rng(1), 0.3, 0.5, 0.1, 1.1
    gauss = lambda x, m, s: np.exp(-(x - m) ** 2 / (2 * s**2)) / (s * math.sqrt(2 * math.pi))  # noqa: E731
    s = 1 / math.sqrt(1 / q**2 + 1 / r**2)
    m = s**2 * (xp / q**2 + z / r**2)
    x = m + s * rng.standard_normal(1000)
    w = gauss(z, x, r) * gauss(x, xp, q) / gauss(x, m, s)
    assert w == pytest.approx(np.full(1000, gauss(z, xp, math.hypot(q, r))))


def test_correlated_rays_are_tempered_exactly():
    """Equicorrelated noise: the true log likelihood of x is the independent one divided by 1 + (m-1) rho."""
    m, rho, sigma = 60, 0.15, 0.1
    z = np.random.default_rng(2).normal(size=m)
    C = sigma**2 * ((1 - rho) * np.eye(m) + rho)
    true = lambda x: -0.5 * (z - x) @ np.linalg.solve(C, z - x)                               # noqa: E731
    naive = lambda x: -0.5 * np.sum((z - x) ** 2) / sigma**2                                  # noqa: E731
    tau = 1 + (m - 1) * rho
    assert true(0.2) - true(0.0) == pytest.approx((naive(0.2) - naive(0.0)) / tau)


# ------------------------------------------------------------------ resampling
@pytest.mark.parametrize("method", [p.multinomial, p.systematic, p.golden])
def test_resampling_is_unbiased(method):
    rng = np.random.default_rng(3)
    w = rng.dirichlet(np.ones(20))
    count = np.mean([np.bincount(method(w, 50, rng), minlength=20) for _ in range(20000)], axis=0)
    assert count == pytest.approx(50 * w, abs=0.06)


def test_systematic_counts_and_variance():
    rng = np.random.default_rng(4)
    w = rng.dirichlet(np.ones(20))
    count = np.array([np.bincount(p.systematic(w, 50, rng), minlength=20) for _ in range(20000)])
    assert np.all(count >= np.floor(50 * w - 1e-9)) and np.all(count <= np.ceil(50 * w + 1e-9))
    f = 50 * w % 1
    assert count.var(axis=0) == pytest.approx(f * (1 - f), abs=0.01)
    assert (p.systematic(np.full(500, 1 / 500), 500, rng) == np.arange(500)).all()


def test_golden_stays_even_for_every_prefix():
    rng = np.random.default_rng(5)
    w = rng.dirichlet(np.ones(20))
    pick = p.golden(w, 2000, rng)
    for n in (10, 37, 211, 1234, 2000):
        assert np.abs(np.bincount(pick[:n], minlength=20) - n * w).max() < 3


def test_ancestors_after_multinomial_resampling():
    left = np.mean([p.lineages(p.multinomial, 500, 50, s) for s in range(20)], axis=0)
    assert left[9] == pytest.approx(1000 / 12, rel=0.1) and left[49] == pytest.approx(1000 / 52, rel=0.15)


def test_cube_root_removes_the_skew_of_chi_square():
    x = (np.random.default_rng(6).chisquare(49, 400000) / 49) ** (1 / 3)
    assert x.mean() == pytest.approx(1 - 2 / (9 * 49), abs=2e-4)
    assert x.var() == pytest.approx(2 / (9 * 49), rel=0.01)


# ------------------------------------------------------------------ beam model
@pytest.mark.parametrize("z_exp", [0.05, 1.0, 4.0, 7.95])
def test_beam_parts_integrate_to_one(z_exp):
    z = np.linspace(0, c4.R_MAX, 400001)[:-1]
    parts = p.beam_parts(z, np.full(len(z), z_exp), 0.05, 0.8)
    area = parts.sum(axis=1) * (z[1] - z[0])
    assert area[[0, 1, 3]] == pytest.approx([1, 1, 1], abs=1e-3)
    assert p.beam_parts(np.array([c4.R_MAX]), np.array([z_exp]), 0.05, 0.8)[2, 0] == 1


def test_ray_casting_on_the_grid():
    rng = np.random.default_rng(7)
    x, y, a = rng.uniform(-2.3, 1.4, 5000), rng.uniform(-1.6, 2.0, 5000), rng.uniform(-np.pi, np.pi, 5000)
    e = p.cast(FIELD, x, y, a) - c3.raycast(x, y, a)
    assert abs(np.median(e)) < 0.03 and np.mean(np.abs(e) < 0.1) > 0.97


def test_beam_model_does_not_see_through_walls():
    w = np.array([0.80, 0.10, 0.02, 0.08])
    seen, hidden = (w @ p.beam_parts(np.array([2.0]), np.array([z]), 0.05, 1.0)[:, 0] for z in (2.0, 1.0))
    assert seen / hidden > 500


def test_em_recovers_the_beam_parameters():
    rng, n = np.random.default_rng(8), 20000
    z_exp = rng.uniform(1, 5, n)
    w, sigma, lam = np.array([0.7, 0.15, 0.05, 0.1]), 0.04, 0.8
    kind = rng.choice(4, n, p=w)
    z = np.choose(kind, [z_exp + sigma * rng.standard_normal(n),
                         -np.log(1 - rng.random(n) * -np.expm1(-lam * z_exp)) / lam,
                         np.full(n, c4.R_MAX), c4.R_MAX * rng.random(n)])
    wf, sf, lf = p.fit_beam(z, z_exp)
    assert wf == pytest.approx(w, abs=0.02) and sf == pytest.approx(sigma, rel=0.05)
    assert lf == pytest.approx(lam, rel=0.2)
    assert p.fit_beam(z, z_exp, truncated=False)[2] > 1.2 * lam
    like = [np.log(w_ @ p.beam_parts(z, z_exp, s_, l_)).sum()
            for w_, s_, l_ in (p.fit_beam(z, z_exp, k) for k in (1, 2, 4, 8, 16))]
    assert (np.diff(like) > -1e-6).all()


# ------------------------------------------------------------------ recovery
def test_injection_without_margin_never_grows():
    b = 1 / 2000
    assert p.injection_step(b, 20.0)[0] == pytest.approx(b)
    assert p.injection_step(b, 7.0, nu=2.0)[0] == pytest.approx(2 * b)
    assert p.injection_step(b, 20.0, p_max=0.5)[0] == pytest.approx(10 * b, rel=0.02)


def test_injection_settles_below_the_cap():
    b = 1 / 2000
    for _ in range(60):
        b, _ = p.injection_step(b, 20.0, p_max=0.5)
    assert b == pytest.approx((0.5 * 20 - 1) / 19)


def test_filter_tracks_a_circle():
    r = p.track(drive=dict(laps=1, segments=c4.CIRCLE), n=500)
    assert r[20:, 1].max() < 0.04 and np.degrees(r[20:, 2].max()) < 1.5


def test_kidnapped_robot_needs_injection():
    kw = dict(drive=dict(laps=2, segments=c4.CIRCLE), kidnap=(6.0, (-1.2, 1.0, 2.0)))
    assert not math.isfinite(c4.settle_time(p.track(**kw)))
    found = [math.isfinite(c4.settle_time(p.track(seed=s, a_slow=0.001, a_fast=0.1, nu=2.0, p_max=0.5, **kw)))
             for s in range(4)]
    assert sum(found) >= 3
