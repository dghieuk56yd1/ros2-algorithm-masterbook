"""Tests of basic_algorithms.py: python3 -m pytest -q docs/scripts/test_basic_algorithms.py

The comparisons with SciPy are skipped without it.
"""
import math

import numpy as np
import pytest

import basic_algorithms as ba


def test_ema_and_moving_average_have_equal_noise_and_lag():
    n = 9
    noise = np.random.default_rng(0).normal(size=200_000)
    assert ba.moving_average(noise, n)[100:].std() == pytest.approx(1 / 3, rel=0.02)
    assert ba.ema(noise, 2 / (n + 1))[100:].std() == pytest.approx(1 / 3, rel=0.02)
    ramp = np.arange(500.0)
    assert ramp[-1] - ba.moving_average(ramp, n)[-1] == pytest.approx(4)
    assert ramp[-1] - ba.ema(ramp, 2 / (n + 1))[-1] == pytest.approx(4)


def test_median_removes_a_lone_spike():
    x = np.full(50, 5.0)
    x[25] = 1e6
    assert (ba.median(x, 5) == 5.0).all()


def test_butterworth_matches_scipy():
    signal = pytest.importorskip("scipy.signal")
    x = np.random.default_rng(1).normal(size=400)
    b, a = signal.butter(2, 3.5, fs=100)
    want = signal.lfilter(b, a, x, zi=signal.lfilter_zi(b, a) * x[0])[0]
    assert np.allclose(ba.butterworth2(x, 3.5, 100), want)


def test_rls_without_forgetting_is_batch_least_squares():
    log, _ = ba.wheel_log()
    est = ba.Rls(3, p0=1e8)
    for row in log[:200]:
        est.update(row[:3], row[3])
    assert np.allclose(est.theta, np.linalg.lstsq(log[:200, :3], log[:200, 3], rcond=None)[0], atol=1e-5)


def test_rls_with_forgetting_is_weighted_least_squares():
    log, _ = ba.wheel_log()
    lam, n = 0.95, 400
    est = ba.Rls(3, lam, p0=1e3)
    for row in log[:n]:
        est.update(row[:3], row[3])
    w = np.sqrt(lam ** np.arange(n - 1, -1, -1))
    assert np.allclose(est.theta, np.linalg.lstsq(log[:n, :3] * w[:, None], log[:n, 3] * w, rcond=None)[0], atol=1e-6)


def random_grid(seed, shape=(30, 40), density=0.3):
    rng = np.random.default_rng(seed)
    b = rng.random(shape) < density
    b[1, 1] = False
    return b


@pytest.mark.parametrize("seed", range(5))
def test_wavefront_equals_dijkstra_and_its_path_is_legal(seed):
    b = random_grid(seed)
    dist = ba.wavefront(b, (1, 1))
    ref, _ = ba.dijkstra4(b, (1, 1))
    assert {tuple(c): dist[tuple(c)] for c in np.argwhere(dist >= 0)} == ref
    start = tuple(np.unravel_index(dist.argmax(), dist.shape))
    path = ba.descend(dist, start)
    assert len(path) == dist[start] + 1 and path[-1] == (1, 1)
    assert not any(b[c] for c in path)
    assert all(abs(p[0] - q[0]) + abs(p[1] - q[1]) == 1 for p, q in zip(path, path[1:]))


@pytest.mark.parametrize("seed", range(5))
def test_distance_transform_is_exact(seed):
    b = random_grid(seed, density=0.02)
    b[3, 7] = True
    assert np.allclose(ba.distance_transform(b), ba.distance_brute(b), atol=1e-12)


def test_distance_transform_matches_scipy():
    ndimage = pytest.importorskip("scipy.ndimage")
    b = random_grid(9, (80, 90), 0.01)
    assert np.allclose(ba.distance_transform(b), ndimage.distance_transform_edt(~b))


def test_empty_map_has_infinite_distance():
    assert np.isinf(ba.distance_transform(np.zeros((4, 5), bool))).all()


def test_bug2_reaches_the_goal_whenever_a_path_exists():
    reached, ratios = ba.bug_ratios(300)
    assert reached == 300 and min(ratios) >= 1


def test_bug2_reports_an_unreachable_goal():
    b = np.zeros((20, 20), bool)
    b[5:16, 8:19] = True
    b[6:15, 9:18] = False
    assert ba.bug2(b, (10, 2), (10, 12))[2] is False


def test_repulsion_is_the_gradient_of_its_potential():
    posts, radius, eta, rho0 = np.array([[1.0, 0.5], [0.2, 0.9]]), 0.2, 0.02, 0.6

    def potential(q):
        rho = np.linalg.norm(q - posts, axis=1) - radius
        return (0.5 * eta * np.where(rho < rho0, (1 / rho - 1 / rho0) ** 2, 0)).sum()

    q, h = np.array([0.6, 0.4]), 1e-6
    grad = [(potential(q + d) - potential(q - d)) / (2 * h) for d in np.eye(2) * h]
    assert np.allclose(ba.repulse(q, posts, radius), -np.array(grad), rtol=1e-5)


def test_vfh_goes_straight_in_free_space_and_turns_from_a_wall():
    assert ba.vfh_direction(np.empty((0, 2)), 0.3, 0.0)[0] == 0.3
    wall = np.column_stack([np.full(41, 0.5), np.linspace(-0.4, 1.0, 41)])      # longer on the left
    direction, _ = ba.vfh_direction(wall, 0.0, 0.0)
    assert -math.radians(105) < direction < -math.radians(60)


def test_vfh_never_hits_and_the_field_gets_stuck():
    out = ba.local_trials(30)
    assert out["VFH+"][0]["hit"] == 0 and out["VFH+"][0]["arrived"] == 30
    assert out["field, rho0 0.6"][0]["stuck"] > 0


def test_stanley_offset_decays_exponentially_on_a_line():
    path = np.column_stack([np.arange(0, 8, 0.02), np.zeros(400), np.zeros(400)])
    log = ba.drive_car("stanley", v=0.5, e0=0.05, path=path)
    t = log[np.argmax(log[:, 4] < 0.05 / math.e), 0]
    assert t == pytest.approx(1.2, abs=0.05)
