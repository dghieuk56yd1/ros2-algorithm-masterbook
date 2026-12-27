"""Tests of intermediate_algorithms.py: python3 -m pytest -q docs/scripts/test_intermediate_algorithms.py

The comparisons with SciPy are skipped without it.
"""
import itertools
import math

import numpy as np
import pytest

import intermediate_algorithms as ia
from basic_algorithms import rooms, wavefront


def test_relay_oscillation_matches_the_exact_solution():
    a, tu = ia.relay_test(ia.Lag())
    grow = math.exp(ia.DEAD / ia.TAU)
    assert a == pytest.approx(ia.GAIN * 0.2 * (1 - 1 / grow), rel=0.02)
    assert tu == pytest.approx(2 * ia.TAU * math.log(2 * grow - 1), rel=0.02)


def test_ultimate_gain_is_the_edge_of_stability():
    ku, tu = ia.ultimate_exact()
    for factor, stable in ((0.9, True), (1.1, False)):
        y = ia.run_pi(factor * ku, 0.0, ia.Lag(), target=0.1, seconds=4, period=0.001, limit=1e9)
        early, late = np.ptp(y[500:1000]), np.ptp(y[-500:])
        assert (late < early) == stable


def test_eso_poles_and_steady_estimate():
    a, b0, w, dt = 12.5, 192.0, 60.0, 0.02
    eso = ia.Eso(a, b0, w, dt)
    poles = np.linalg.eigvals((np.eye(2) - np.outer(eso.L, [1, 0])) @ eso.F)
    assert np.allclose(np.abs(poles), math.exp(-w * dt), atol=1e-6)
    r = ia.run_eso()
    assert r[-1, 0] == pytest.approx(4.0, abs=1e-3) and r[-1, 2] == pytest.approx(-0.1 * ia.GAIN / ia.TAU, rel=0.01)


def test_smith_with_exact_model_is_the_delay_free_loop_shifted():
    kp, ki = 0.065, 0.8125
    fast = ia.run_smith(kp, ki, 0.0, dead_model=0.0)
    late = ia.run_smith(kp, ki, 0.2)
    assert np.allclose(late[200:], fast[:-200], atol=1e-9)


def test_dbscan_matches_sklearn():
    cluster = pytest.importorskip("sklearn.cluster")
    p = np.random.default_rng(0).random((200, 2))
    ours, ref = ia.dbscan(p, 0.07, 4), cluster.DBSCAN(eps=0.07, min_samples=4)
    want = ref.fit(p).labels_
    core = ref.core_sample_indices_
    assert ((ours < 0) == (want < 0)).all()
    assert len({(a, b) for a, b in zip(ours[core], want[core])}) == want.max() + 1       # same clusters, maybe renamed


def test_features_of_the_room():
    err, _ = ia.corner_errors(20)
    assert np.isfinite(err).all() and np.sqrt((err ** 2).mean()) < 0.01
    c, r = ia.fit_circle(np.array([[1, 0], [0, 1], [-1, 0], [0, -1.0]]) * 2 + [3, 4])
    assert np.allclose(c, [3, 4]) and r == pytest.approx(2)


@pytest.mark.parametrize("seed", range(20))
def test_hungarian_is_optimal(seed):
    rng = np.random.default_rng(seed)
    n, m = rng.integers(1, 6), rng.integers(6, 8)
    c = rng.random((n, m)) * 10 - 3
    best = min(sum(c[i, j] for i, j in enumerate(p)) for p in itertools.permutations(range(m), int(n)))
    a = ia.hungarian(c)
    assert len(set(a)) == n and c[np.arange(n), a].sum() == pytest.approx(best)


def test_hungarian_matches_scipy():
    optimize = pytest.importorskip("scipy.optimize")
    c = np.random.default_rng(3).random((60, 80))
    r, k = optimize.linear_sum_assignment(c)
    assert c[np.arange(60), ia.hungarian(c)].sum() == pytest.approx(c[r, k].sum())


def test_tracker_follows_one_object():
    tracker = ia.Tracker()
    for k in range(30):
        tracks = tracker.step(np.array([[0.1 * k, 1.0]]), 0.1)
    assert len(tracks) == 1 and tracks[0].id == 0
    assert np.allclose(tracks[0].x, [2.9, 1.0, 1.0, 0.0], atol=0.02)


def test_prm_paths_are_free_and_not_shorter_than_the_line():
    w = ia.prm_world()
    m = ia.Prm(w, 300, seed=1)
    a, b = np.array([0.5, 0.5]), np.array([9.5, 5.5])
    path, length = m.query(a, b)
    assert np.array_equal(path[0], a) and np.array_equal(path[-1], b)
    assert all(w.free(p, q) for p, q in zip(path, path[1:]))
    assert length == pytest.approx(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
    assert length > np.linalg.norm(b - a)


def test_decomposition_is_a_partition_of_the_free_space():
    b = rooms()
    count = np.zeros(b.shape, int)
    for cell in ia.cells_of(b):
        for i, a, z in cell:
            count[a:z + 1, i] += 1
    assert (count == ~b).all()


def test_coverage_is_complete():
    b = rooms()
    stand = ia.swell(b, 2)
    path = ia.cover(stand, (5, 5), 5)
    assert not any(stand[c] for c in path)
    assert (ia.painted(path, b.shape, 5)[~b] > 0).mean() > 0.99


def test_exploration_sees_the_whole_floor():
    b = ia.office()
    known, path, log = ia.explore(b, (29, 5))
    floor = wavefront(b, (29, 5)) >= 0
    assert (known[floor] == ia.FREE).mean() > 0.99 and not any(b[c] for c in path)
    assert not ((known == ia.FREE) & b).any()
