"""Tests for chapter 14 (SLAM). The comparison with GTSAM is skipped when gtsam is not installed."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import lidar_scan as c3  # noqa: E402
import amcl_localization as c4  # noqa: E402
import slam_occupancy_posegraph as s  # noqa: E402
from estimation_ekf2d import numeric_jacobian  # noqa: E402
from se3_quaternion_slerp import exp_se3, inv_se3, log_se3, log_so3  # noqa: E402

I6 = np.eye(6)


# ------------------------------------------------------------------ occupancy grid
def test_bresenham():
    rng = np.random.default_rng(0)
    for x0, y0, x1, y1 in rng.integers(-30, 30, (300, 4)).tolist() + [[3, 3, 3, 3]]:
        c = np.array(s.bresenham(x0, y0, x1, y1))
        assert tuple(c[0]) == (x0, y0) and tuple(c[-1]) == (x1, y1)
        d = np.array([x1 - x0, y1 - y0])
        assert len(c) == np.abs(d).max() + 1                                    # one cell per column (or row)
        if len(c) > 1:
            assert np.abs(np.diff(c, axis=0)).max() == 1                        # connected
            off = np.abs(d[0] * (c[:, 1] - y0) - d[1] * (c[:, 0] - x0)) / np.abs(d).max()
            assert off.max() <= 0.5 + 1e-9                                      # within half a cell of the true line
    assert s.bresenham(0, 0, 5, 2) == [(0, 0), (1, 0), (2, 1), (3, 1), (4, 2), (5, 2)]


def test_log_odds_equals_bayes():
    rng, p, l = np.random.default_rng(1), 0.5, 0.0
    for hit in rng.random(30) < 0.5:
        q = 0.7 if hit else 0.4
        p = p * q / (p * q + (1 - p) * (1 - q))
        l += s.logit(q)
    assert 1 / (1 + math.exp(-l)) == pytest.approx(p)


def test_grid_update():
    g = s.LogOddsGrid(shape=(20, 60), origin=(0.0, 0.0))
    pose, wall = (0.125, 0.525, 0.0), np.array([[1.5, 0.0], [1.5, 0.001], [9.0, 0.0]])
    g.integrate(pose, wall)                                  # two rays into one cell, one ray without echo
    row = g.l[10]
    assert row[32] == pytest.approx(s.logit(0.7))            # hit counted once, and not cancelled by the far ray
    assert np.allclose(row[2:32], s.logit(0.4)) and np.all(row[33:] == pytest.approx(s.logit(0.4)))
    assert np.all(np.delete(g.l, 10, axis=0) == 0)
    msg = g.to_msg()
    assert msg[10, 32] == 70 and msg[10, 5] == 40 and msg[0, 0] == -1
    for _ in range(50):
        g.integrate(pose, wall)
    assert g.l.max() == 3.5 and g.l.min() == -3.5            # clamped


# ------------------------------------------------------------------ FastSLAM
def test_fastslam_beats_odometry_and_forgets_its_past():
    r = np.array([[s.rbpf_run((n, seed)) for seed in range(4)] for n in (0, 100)])
    assert r[1, :, 0].mean() < 0.6 * r[0, :, 0].mean()
    assert r[1, :, 1].max() <= 3                             # almost all first-lap diversity is gone


# ------------------------------------------------------------------ pose graph
def test_edge_jacobians():
    rng = np.random.default_rng(2)
    for _ in range(5):
        Ti, Tj, Z = (exp_se3(rng.normal(0, 0.2, 6)) for _ in range(3))
        e, Ji, Jj = s.edge_error(Ti, Tj, Z)
        err = lambda a, b: log_se3(inv_se3(Z) @ inv_se3(Ti @ exp_se3(a)) @ Tj @ exp_se3(b))   # noqa: E731
        assert np.allclose(numeric_jacobian(lambda d: err(d, np.zeros(6)), np.zeros(6)), Ji, atol=1e-6)
        assert np.allclose(numeric_jacobian(lambda d: err(np.zeros(6), d), np.zeros(6)), Jj, atol=1e-6)


def test_planar_graph_stays_planar():
    truth, poses, edges = s.square_graph(0, false=False)
    out, costs = s.optimize(poses, edges, s.SE2)
    assert np.allclose([T[2, 3] for T in out], 0) and np.allclose([T[2, 2] for T in out], 1)
    wide = []                                                # same optimum with all six coordinates
    for i, j, Z, info, kernel in edges:
        W = 1000 * np.eye(6)
        W[np.ix_(s.SE2, s.SE2)] = info
        wide.append((i, j, Z, W, kernel))
    full, _ = s.optimize(poses, wide, s.SE3)
    assert np.allclose(np.array(out), np.array(full), atol=1e-6)
    assert np.all(np.diff(costs) <= 1e-9) and s.position_rms(out, truth) < 0.5 * s.position_rms(poses, truth)


@pytest.mark.parametrize("kernel", [None, ("huber", 1.345), ("cauchy", 2.385)])
def test_gradient_is_zero_at_the_optimum(kernel):
    truth, poses, edges = s.loop_3d(12)
    edges = [(*e[:4], kernel) for e in edges]
    out, _ = s.optimize(poses, edges, iters=60, tol=1e-10)

    def total(d):
        moved = [out[0]] + [T @ exp_se3(x) for T, x in zip(out[1:], d.reshape(-1, 6))]
        return s.cost(moved, edges, s.SE3)
    g = numeric_jacobian(total, np.zeros(6 * 11), 1e-5)
    assert np.abs(g).max() < 1e-2 * np.sqrt(edges[0][3].max())


def test_robust_weight_is_the_derivative_of_rho():
    for k in (None, ("huber", 1.3), ("cauchy", 2.0)):
        for s2 in (0.5, 1.6, 50.0):
            num = (s.robust(s2 + 1e-6, k)[0] - s.robust(s2 - 1e-6, k)[0]) / 2e-6
            assert s.robust(s2, k)[1] == pytest.approx(num, rel=1e-5)


def test_sparse_cholesky_matches_dense():
    rng = np.random.default_rng(3)
    H = s.chain_graph(30, [(2, 20), (5, 28), (0, 29)])
    for v in H:                                              # general, not multiples of I
        for u in H[v]:
            if u > v:
                H[v][u] = -0.3 * rng.random((6, 6))
                H[u][v] = H[v][u].T
    D = np.zeros((180, 180))
    for v, row in H.items():
        for u, B in row.items():
            D[6 * v:6 * v + 6, 6 * u:6 * u + 6] = B
    b, order = rng.normal(size=(30, 6)), s.min_degree(H)
    L = s.block_cholesky(H, order)
    assert np.allclose(s.solve_cholesky(L, order, b).ravel(), np.linalg.solve(D, b.ravel()))
    natural = s.block_cholesky(H, list(range(30)))
    assert sum(len(c) for _, c in L.values()) < sum(len(c) for _, c in natural.values())


def test_matches_gtsam():
    gtsam = pytest.importorskip("gtsam")
    truth, poses, edges = s.loop_3d()
    order = [3, 4, 5, 0, 1, 2]                               # GTSAM twists are [w, v]
    graph, init = gtsam.NonlinearFactorGraph(), gtsam.Values()
    graph.add(gtsam.NonlinearEqualityPose3(0, gtsam.Pose3(poses[0])))
    for i, T in enumerate(poses):
        init.insert(i, gtsam.Pose3(T))
    for i, j, Z, info, _ in edges:
        noise = gtsam.noiseModel.Gaussian.Information(info[np.ix_(order, order)])
        graph.add(gtsam.BetweenFactorPose3(i, j, gtsam.Pose3(Z), noise))
    params = gtsam.LevenbergMarquardtParams()
    params.setRelativeErrorTol(1e-12)
    result = gtsam.LevenbergMarquardtOptimizer(graph, init, params).optimize()
    ours, costs = s.optimize(poses, edges)
    assert costs[-1] == pytest.approx(2 * graph.error(result), rel=1e-6)        # GTSAM reports half of it
    for i, T in enumerate(ours):
        assert np.allclose(T, result.atPose3(i).matrix(), atol=1e-4)


# ------------------------------------------------------------------ loop closure
def test_branch_and_bound_is_exact():
    rng = np.random.default_rng(4)
    ref = rng.uniform(-2, 2, (80, 2))
    m = s.Correlative(ref, margin=1.0)
    for k in range(4):
        true = np.array([*rng.uniform(-0.3, 0.3, 2), rng.uniform(-0.2, 0.2)])
        p = c3.apply(c3.invert(true), ref[::2])
        kw = dict(window=0.5, angle=math.radians(15), step=math.radians(1))
        a, sa, na = m.match(p, (0, 0, 0), exhaustive=True, **kw)
        b, sb, nb = m.match(p, (0, 0, 0), **kw)
        assert sa == pytest.approx(sb) and nb < na / 10
        assert np.hypot(*(b - true)[:2]) < 0.08 and abs(b[2] - true[2]) < math.radians(2)


def test_bounds_are_upper_bounds():
    rng = np.random.default_rng(5)
    m = s.Correlative(rng.uniform(-1, 1, (40, 2)))
    cells = rng.integers(10, 80, (25, 2))
    fine = np.stack(np.meshgrid(range(8), range(8), indexing="ij"), axis=-1).reshape(-1, 2)
    assert m.bound(3, cells, np.zeros((1, 2), int))[0] >= m.bound(0, cells, fine).max() - 1e-12


def test_robust_kernels_against_a_false_loop():
    r = {k: np.mean([s.false_loop_run((seed, k, c))[0] for seed in range(4)])
         for k, c in (("none", 0), ("huber", 1.345), ("cauchy", 2.385))}
    assert r["cauchy"] < r["huber"] < 0.3 * r["none"] and r["cauchy"] < 0.2


def test_scan_context_finds_place_and_heading():
    rng = np.random.default_rng(6)
    worlds = [s.city(k) for k in range(8)]
    maps = [s.scan_context(s.scan_3d(w, 0, 0, 0, rng)) for w in worlds]
    q = s.scan_context(s.scan_3d(worlds[3], 0.3, 0.2, math.radians(-90), rng))
    d = [s.context_distance(q, m) for m in maps]
    assert np.argmin([v[0] for v in d]) == 3
    assert d[3][1] * 6 % 360 == pytest.approx(270, abs=6)
    assert np.allclose(s.ring_key(np.roll(maps[0], 7, axis=1)), s.ring_key(maps[0]))


# ------------------------------------------------------------------ iterated EKF
def test_iterated_ekf_reaches_the_map_estimate():
    """At the end the gradient of prior + measurement cost vanishes; one step is not enough."""
    rng = np.random.default_rng(7)
    truth = exp_se3([1.0, -0.5, 0.2, 0.1, -0.1, 0.8])
    p, n, d = s.lidar_planes(truth, 300, rng, 0.02)
    sig = np.r_[np.full(3, 0.3), np.full(3, 0.2)]
    T0 = truth @ exp_se3(rng.normal(0, sig))
    P = np.diag(sig ** 2)

    def cost(T):
        x = log_se3(inv_se3(T0) @ T)
        r = np.einsum("ni,ni->n", n, p @ T[:3, :3].T + T[:3, 3]) + d
        return x @ np.linalg.solve(P, x) + r @ r / 0.02 ** 2
    T1, _, _ = s.iterated_ekf(T0, P, p, n, d, 0.02, iters=1)
    T9, cov, used = s.iterated_ekf(T0, P, p, n, d, 0.02, iters=9)
    g = [np.abs(numeric_jacobian(lambda x: cost(T @ exp_se3(x)), np.zeros(6))).max() for T in (T1, T9)]
    assert g[1] < 1.0 < g[0] and used <= 6
    assert np.all(np.linalg.eigvalsh(0.5 * (cov + cov.T)) > 0)


# ------------------------------------------------------------------ whole pipeline
def test_small_slam():
    drive = c4.Drive(laps=2, noise=0.1)
    poses, scans, edges, truth, loops = s.slam_front_end(drive)
    out, costs = s.optimize(poses, edges, s.SE2)
    assert len(loops) >= 10 and costs[-1] < 0.1 * costs[0]
    assert s.position_rms(out, truth) < 0.25 * s.position_rms(poses, truth)
    walls = c4.grid_map()
    before, after = (s.map_scores(s.build_map(p, scans), walls)[1] for p in (poses, out))
    assert before < 0.5 and after > 0.8


# ------------------------------------------------------------------ additions: marginals, agreement of loops, IMU
def test_marginalizing_keeps_the_remaining_estimate():
    rng = np.random.default_rng(11)
    A = rng.normal(size=(9, 9))
    H, b, keep = A @ A.T + np.eye(9), rng.normal(size=9), np.array([1, 4, 5, 8])
    Hm, bm = s.marginalize(H, b, keep)
    assert np.linalg.solve(Hm, bm) == pytest.approx(np.linalg.solve(H, b)[keep])
    assert np.linalg.inv(Hm) == pytest.approx(np.linalg.inv(H)[np.ix_(keep, keep)])


def test_loop_uncertainty_is_a_bridge():
    n, sigma, loop = 20, 0.1, 0.05
    H = np.zeros((n + 1, n + 1))
    for i in range(n):
        H[np.ix_([i, i + 1], [i, i + 1])] += np.array([[1, -1], [-1, 1]]) / sigma**2
    H[n, n] += 1 / loop**2
    exact = np.sqrt(np.diag(np.linalg.inv(H[1:, 1:])))
    assert s.chain_sigma([sigma] * n, loop) == pytest.approx(exact)
    assert abs(int(np.argmax(exact)) + 1 - n / 2) <= 1


def test_gauge_freedom_has_six_dimensions():
    """Free every node: H of a connected graph loses exactly 6 directions, one per rigid motion."""
    rng = np.random.default_rng(12)
    T = [s.exp_se3(rng.normal(0, 0.5, 6)) for _ in range(5)]
    H = np.zeros((30, 30))
    for i, j in ((0, 1), (1, 2), (2, 3), (3, 4), (0, 4)):
        _, Ji, Jj = s.edge_error(T[i], T[j], s.inv_se3(T[i]) @ T[j] @ s.exp_se3(rng.normal(0, 0.1, 6)))
        J = np.zeros((6, 30))
        J[:, 6 * i:6 * i + 6], J[:, 6 * j:6 * j + 6] = Ji, Jj
        H += J.T @ J
    lam = np.linalg.eigvalsh(H)
    assert np.sum(lam < 1e-9) == 6 and lam[6] > 1e-3


def test_covariance_of_composed_and_reversed_transforms():
    rng = np.random.default_rng(13)
    A, B = (s.exp_se3(rng.normal(0, 1, 6)) for _ in range(2))
    Sa, Sb = (np.diag(rng.uniform(0.5, 1, 6)) * 1e-4 for _ in range(2))
    (C, Sc), (D, Sd) = s.chain((A, Sa), (B, Sb)), s.reverse((A, Sa))
    ea, eb = rng.multivariate_normal(np.zeros(6), Sa, 20000), rng.multivariate_normal(np.zeros(6), Sb, 20000)
    c = np.array([s.log_se3(s.inv_se3(C) @ A @ s.exp_se3(x) @ B @ s.exp_se3(y)) for x, y in zip(ea[:4000], eb)])
    d = np.array([s.log_se3(s.inv_se3(D) @ s.inv_se3(A @ s.exp_se3(x))) for x in ea[:4000]])
    assert np.cov(c.T) == pytest.approx(Sc, abs=3e-5) and np.cov(d.T) == pytest.approx(Sd, abs=3e-5)


def test_consistent_set_drops_the_false_loops():
    r = s.false_set_run((0, 0.05, 4, 2))
    assert r[5:] == [4, 0] and r[3] < 0.2 * r[0]


@pytest.mark.parametrize("seed", range(3))
def test_imu_jacobian(seed):
    rng = np.random.default_rng(seed)
    x = (s.exp_so3(rng.normal(size=3)), *rng.normal(size=(2, 3)), *rng.normal(0, 0.05, (2, 3)), np.array([0, 0, -9.81]))
    gyro, acc, dt, h = rng.normal(size=3), rng.normal(0, 5, 3), 0.01, 1e-5
    y, F = s.imu_step(x, gyro, acc, dt)

    def moved(d):
        R, *rest = x
        return s.imu_step((R @ s.exp_so3(d[:3]), *(r + d[3 * k + 3:3 * k + 6] for k, r in enumerate(rest))), gyro, acc, dt)[0]

    for k in range(18):
        d = np.zeros(18)
        d[k] = h
        up, down = moved(d), moved(-d)
        col = np.concatenate([log_so3(down[0].T @ up[0])] + [a - b for a, b in zip(up[1:], down[1:])]) / (2 * h)
        assert F[:, k] == pytest.approx(col, abs=1e-6)


def test_tight_update_leaves_the_free_direction_to_the_prior():
    rng = np.random.default_rng(14)
    p, n, d = s.lidar_planes(np.eye(4), 600, rng, 0.02)
    side = np.abs(n[:, 0]) < 0.5
    T, P, _ = s.iterated_ekf(s.exp_se3(np.array([0.05, 0.05, 0.05, 0, 0, 0])), np.diag([0.05**2] * 3 + [0.03**2] * 3),
                             p[side], n[side], d[side], 0.02)
    assert T[0, 3] == pytest.approx(0.05, abs=2e-3) and np.sqrt(P[0, 0]) == pytest.approx(0.05, rel=0.02)
    assert np.abs(T[1:3, 3]).max() < 5e-3
