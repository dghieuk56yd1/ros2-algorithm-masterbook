"""Tests of advanced_algorithms.py: python3 -m pytest -q docs/scripts/test_advanced_algorithms.py

The comparisons with SciPy and OpenCV are skipped without them.
"""
import itertools
import math

import numpy as np
import pytest

import advanced_algorithms as aa
from handeye_axxb import rot_exp, rot_log


def test_tsdf_error_falls_with_the_number_of_scans():
    one, many = aa.tsdf_run(1, seed=3)[0], aa.tsdf_run(16, seed=3)[0]
    assert many < 0.5 * one and many < 0.005


def test_value_iteration_solves_the_bellman_equation():
    g = aa.Grid()
    V, Q, change = aa.value_iteration(g)
    assert np.allclose(V, aa.policy_value(g, Q.argmax(axis=0)), atol=1e-6)
    assert all(b <= g.gamma * a + 1e-12 for a, b in zip(change, change[1:]))


def test_q_learning_gets_close_to_the_optimum():
    g = aa.Grid()
    V = aa.value_iteration(g)[0]
    Q, _ = aa.q_learning(g, 2000, np.random.default_rng(0))
    s = g.index[(2, 0)]
    assert V[s] - aa.policy_value(g, Q.argmax(axis=0))[s] < 0.1


def joint_optimum(b, starts, goals):
    """Dijkstra in the joint space of two robots: the reference for the sum of arrival times."""
    import heapq
    moves = aa.STEPS4 + ((0, 0),)
    heap, seen = [(0, tuple(starts), (False, False))], set()
    while heap:
        c, s, parked = heapq.heappop(heap)
        if all(parked):
            return c
        if (s, parked) in seen:
            continue
        seen.add((s, parked))
        for flags in itertools.product((False, True), repeat=2):        # decide to stay at the goal for ever
            if any(f and s[k] != goals[k] for k, f in enumerate(flags)) or any(p and not f for p, f in zip(parked, flags)):
                continue
            if flags != parked:
                heapq.heappush(heap, (c, s, flags))
        options = [[(0, 0)] if parked[k] else moves for k in range(2)]
        for m in itertools.product(*options):
            v = tuple((s[k][0] + m[k][0], s[k][1] + m[k][1]) for k in range(2))
            if v[0] == v[1] or (v[0] == s[1] and v[1] == s[0]):
                continue
            if any(not (0 <= q[0] < b.shape[0] and 0 <= q[1] < b.shape[1]) or b[q] for q in v):
                continue
            heapq.heappush(heap, (c + 2 - sum(parked), v, parked))
    return math.inf


@pytest.mark.parametrize("seed", range(6))
def test_cbs_is_optimal_for_two_robots(seed):
    b, s, g = aa.fleet(seed, 2, size=4, density=0.25)
    paths, cost, _ = aa.cbs(b, s, g)
    assert cost == joint_optimum(b, s, g)
    assert aa.first_conflict(paths) is None


def test_cbs_solves_the_corridor_where_priorities_fail():
    b, s, g = aa.corridor()
    assert aa.cbs(b, s, g)[1] == joint_optimum(b, s, g) == 15
    assert aa.prioritized(b, s, g, (0, 1))[0] is None and aa.prioritized(b, s, g, (1, 0))[0] is None


def test_orca_keeps_robots_apart():
    log, gap = aa.crossing(10, tilt=math.radians(10))
    assert gap > -1e-3 and len(log) < 200


def test_orca_line_leaves_a_safe_velocity_alone():
    p, v = np.zeros(2), np.array([0.0, 0.3])
    q, d = aa.orca_line(p, v, 0.2, np.array([3.0, 0.0]), v, 0.2, 2.0, 0.1)
    assert aa.det(d, v - q) > 0


def test_barrier_filter_matches_a_general_solver():
    optimize = pytest.importorskip("scipy.optimize")
    rng = np.random.default_rng(0)
    for _ in range(30):
        A, b, u = rng.normal(size=(3, 2)), -rng.random(3), rng.normal(size=2)
        got = aa.nearest_allowed(u, A, b)
        ref = optimize.minimize(lambda x: ((x - u) ** 2).sum(), np.zeros(2), constraints={"type": "ineq", "fun": lambda x: A @ x - b})
        assert np.allclose(got, ref.x, atol=1e-3)


def test_barrier_filter_never_touches_a_post():
    for seed in range(20):
        end, gap, _, _ = aa.drive_cbf(aa.post_field(np.random.default_rng(seed)))
        assert gap > 0.05


def test_ilqr_solves_a_linear_problem_in_one_iteration_and_matches_a_general_solver():
    task, x0 = aa.parking_task()
    X, U, _, history = aa.ilqr(task, x0, aa.first_guess(task))
    assert all(b < a for a, b in zip(history, history[1:]))
    optimize = pytest.importorskip("scipy.optimize")
    ref = optimize.minimize(lambda u: task.rollout(x0, u.reshape(-1, 2))[1], U.ravel(), method="BFGS",
                            jac=lambda u: aa.total_gradient(task, x0, u.reshape(-1, 2)).ravel(), options=dict(maxiter=500))
    assert history[-1] == pytest.approx(ref.fun, rel=0.01)

    class Line(aa.Parking):                                     # double integrator: x' = v, v' = a, other states idle
        def f(self, x, u):
            return x + self.dt * np.array([x[3], 0, u[1], u[0]])

        def jac(self, x, u):
            A, B = super().jac(np.zeros(4), u)
            A[0, 3] = self.dt
            return A, B

    line = Line(np.array([1.0, 0, 0, 0]), np.array([[50.0, 50.0]]), 0.1)
    history = aa.ilqr(line, x0, np.zeros((60, 2)))[3]
    assert history[1] == pytest.approx(history[-1], rel=1e-5)


def test_gradient_is_the_derivative_of_the_cost():
    task, x0 = aa.parking_task()
    U = aa.first_guess(task, 0.2)
    g = aa.total_gradient(task, x0, U)
    for t, k in ((0, 0), (5, 1), (40, 0)):
        d = np.zeros_like(U)
        d[t, k] = 1e-6
        num = (task.rollout(x0, U + d)[1] - task.rollout(x0, U - d)[1]) / 2e-6
        assert g[t, k] == pytest.approx(num, rel=1e-4, abs=1e-5)


def test_ekf_slam_beats_dead_reckoning_and_builds_the_map():
    rows, f, marks = aa.slam_run(1)
    assert np.sqrt((rows[-200:, 0] ** 2).mean()) < 0.5 * np.sqrt((rows[-200:, 1] ** 2).mean())
    err = [np.linalg.norm(f.x[k:k + 2] - marks[m]) for m, k in f.slot.items()]
    assert len(err) == len(marks) and max(err) < 0.4
    assert np.linalg.eigvalsh(f.P).min() > -1e-10


def test_klt_finds_a_shift_to_subpixel():
    draw = aa.texture()
    d = aa.klt(draw(), draw(3.3, -2.6), 80, 80)
    assert np.allclose(d, [3.3, -2.6], atol=0.05)


def test_klt_matches_opencv():
    cv2 = pytest.importorskip("cv2")
    draw = aa.texture(2)
    a, b = draw(), draw(4.0, 3.0)
    lo, hi = a.min(), a.max()
    ia, ib = [(255 * (np.clip(m, lo, hi) - lo) / (hi - lo)).astype(np.uint8) for m in (a, b)]
    p = np.array([[[80, 80]]], np.float32)
    q, ok, _ = cv2.calcOpticalFlowPyrLK(ia, ib, p, None, winSize=(15, 15), maxLevel=3)
    assert ok[0, 0] == 1 and np.allclose(q[0, 0] - 80, aa.klt(a, b, 80, 80), atol=0.1)


def test_two_view_geometry_is_exact_without_noise():
    a, b, R, t, X = aa.two_views(np.random.default_rng(0), sigma=0)
    E = aa.essential(a, b)
    Re, te = aa.pose_from_essential(E, a, b)
    assert np.linalg.norm(rot_log(Re @ R.T)) < 1e-6 and te @ t / np.linalg.norm(t) == pytest.approx(1)
    assert np.allclose(aa.triangulate(Re, te, a, b)[:, 0] * np.linalg.norm(t), X[:, 2])


def test_right_jacobian():
    w, d = np.array([0.4, -0.7, 0.2]), 1e-6 * np.array([1.0, 2.0, -1.0])
    assert np.allclose(rot_log(rot_exp(w).T @ rot_exp(w + d)), aa.right_jacobian(w) @ d, atol=1e-11)


def test_preintegration_equals_direct_integration_from_any_state():
    gyro, acc, dt = aa.imu_samples()
    pre = aa.preintegrate((gyro, acc, dt), np.zeros(3), np.zeros(3))
    R, v, p, g = rot_exp([0.3, -0.5, 1.0]), np.array([1.0, 2, 3]), np.array([-1.0, 0, 4]), np.array([0, 0, -9.81])
    want = pre.predict(R, v, p)
    for w, a in zip(gyro, acc):
        f = R @ a + g
        p, v, R = p + v * dt + f * dt * dt / 2, v + f * dt, R @ rot_exp(w * dt)
    assert np.allclose(want[0], R) and np.allclose(want[1], v) and np.allclose(want[2], p)


def test_bias_jacobian_is_the_derivative():
    s = aa.imu_samples()
    pre = aa.preintegrate(s, np.zeros(3), np.zeros(3))
    for k in range(6):
        b = np.zeros(6)
        b[k] = 1e-5
        q = aa.preintegrate(s, b[:3], b[3:])
        num = np.concatenate([rot_log(pre.R.T @ q.R), q.v - pre.v, q.p - pre.p]) / 1e-5
        assert np.allclose(pre.J[:, k], num, atol=1e-4)


def test_covariance_matches_monte_carlo():
    zero, pre = np.zeros(3), None
    pre = aa.preintegrate(aa.imu_samples(), zero, zero)
    e = []
    for seed in range(300):
        m = aa.preintegrate(aa.imu_samples(np.random.default_rng(seed)), zero, zero)
        d = np.concatenate([rot_log(pre.R.T @ m.R), m.v - pre.v, m.p - pre.p])
        e.append(d @ np.linalg.solve(pre.cov, d))
    assert np.mean(e) == pytest.approx(9, abs=0.8)
