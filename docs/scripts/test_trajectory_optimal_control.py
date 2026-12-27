"""Tests of trajectory_optimal_control.py (lessons 15.5 and 22.3).

    python3 -m pytest -q docs/scripts/test_trajectory_optimal_control.py
Comparisons with SciPy, OSQP, Ruckig and TOPP-RA are skipped when those packages are missing.
"""
import math

import numpy as np
import pytest

import trajectory_optimal_control as tc


def test_boundary_values_and_closed_form_peaks():
    start, end, T = [0.3, -0.2, 0.5], [1.1, 0.4, -0.7], 1.7
    c = tc.boundary_poly(start, end, T)
    for k in range(3):
        assert tc.poly_eval(c, 0.0, k)[0] == pytest.approx(start[k])
        assert tc.poly_eval(c, T, k)[0] == pytest.approx(end[k])
    t = np.linspace(0, 2, 20001)
    cubic, quintic = tc.boundary_poly([0, 0], [1, 0], 2.0), tc.boundary_poly([0, 0, 0], [1, 0, 0], 2.0)
    assert np.abs(tc.poly_eval(cubic, t, 1)).max() == pytest.approx(1.5 / 2)
    assert np.abs(tc.poly_eval(cubic, t, 2)).max() == pytest.approx(6 / 4)
    assert np.abs(tc.poly_eval(quintic, t, 1)).max() == pytest.approx(1.875 / 2)
    assert np.abs(tc.poly_eval(quintic, t, 2)).max() == pytest.approx(10 / math.sqrt(3) / 4, rel=1e-5)


def test_bspline_partition_of_unity_and_hull():
    ctrl = np.random.default_rng(0).uniform(-1, 1, (8, 2))
    knots = tc.clamped_knots(8, 3)
    for u in np.linspace(0, 1, 37):
        b = np.array([tc.bspline_basis(i, 3, u, knots) for i in range(8)])
        assert b.sum() == pytest.approx(1) and (b >= 0).all() and (b > 1e-12).sum() <= 4
    p = tc.bspline(ctrl, [0.0, 1.0])
    assert np.allclose(p, ctrl[[0, -1]])
    u, h = np.linspace(0.01, 0.99, 50), 1e-6
    d = tc.bspline(tc.bspline_derivative(ctrl), u, 2)
    assert np.allclose(d, (tc.bspline(ctrl, u + h) - tc.bspline(ctrl, u - h)) / (2 * h), atol=1e-4)


def test_min_snap_is_smooth_and_optimal():
    pts, T = [0.0, 1.0, 0.5, 2.0], [1.0, 0.7, 1.4]
    c = tc.min_snap(pts, T)
    for s in range(3):
        assert tc.poly_eval(c[s], 0.0)[0] == pytest.approx(pts[s], abs=1e-8)
        assert tc.poly_eval(c[s], T[s])[0] == pytest.approx(pts[s + 1], abs=1e-8)
    for s in range(2):
        for k in range(1, 7):                                   # only 1 to 3 were imposed
            a, b = tc.poly_eval(c[s], T[s], k)[0], tc.poly_eval(c[s + 1], 0.0, k)[0]
            assert a == pytest.approx(b, rel=1e-5, abs=1e-5)
    best = sum(c[s] @ tc.snap_cost(T[s]) @ c[s] for s in range(3))
    stop = [tc.boundary_poly([a, 0, 0, 0], [b, 0, 0, 0], t) for a, b, t in zip(pts, pts[1:], T)]
    assert best < sum(x @ tc.snap_cost(t) @ x for x, t in zip(stop, T))


def test_topp_equals_trapezoid_on_a_line():
    s, q, d1, d2 = tc.blend_path([(0, 0), (1.0, 0.5)], 0.1)
    t, sd, _ = tc.topp(s, d1, d2, tc.V_C, tc.A_C)
    assert t[-1] == pytest.approx(tc.trapezoid_time(1.0, tc.V_C[0], tc.A_C[0]), rel=2e-3)
    assert np.allclose(q[-1], [1.0, 0.5])


def test_topp_respects_the_limits_and_gains_from_blending():
    pts, last = [(0, 0), (0.8, 0), (0.8, 0.6)], math.inf
    for dev in (0.01, 0.05, 0.1):
        s, q, d1, d2 = tc.blend_path(pts, dev)
        assert np.linalg.norm(q - [0.8, 0], axis=1).min() == pytest.approx(dev, abs=2e-3)
        t, sd, u = tc.topp(s, d1, d2, tc.V_C, tc.A_C)
        assert (np.abs(d1 * sd[:, None]) <= tc.V_C * (1 + 1e-6)).all()
        acc = d1 * u[:, None] + d2 * (sd ** 2)[:, None]
        assert (np.abs(acc[1:-1]) <= tc.A_C * 1.02).all()
        assert t[-1] < last
        last = t[-1]


def test_topp_against_toppra():
    ta = pytest.importorskip("toppra")
    import toppra.algorithm as algo
    import toppra.constraint as con
    ta.setup_logging("ERROR")
    s, q, d1, d2 = tc.blend_path([(0, 0), (0.8, 0), (0.8, 0.6)], 0.1)
    path = ta.SplineInterpolator(s[::5], q[::5])
    limits = [con.JointVelocityConstraint(np.stack([-tc.V_C, tc.V_C], 1)),
              con.JointAccelerationConstraint(np.stack([-tc.A_C, tc.A_C], 1))]
    solver = algo.TOPPRA(limits, path, gridpoints=np.linspace(path.path_interval[0], path.path_interval[1], 600),
                         solver_wrapper="seidel")
    ref = solver.compute_trajectory(0, 0).duration
    assert tc.topp(s, d1, d2, tc.V_C, tc.A_C)[0][-1] == pytest.approx(ref, rel=0.02)


def test_jerk_time_against_ruckig():
    rk = pytest.importorskip("ruckig")
    rng = np.random.default_rng(0)
    for _ in range(100):
        d, v, a, j = 10 ** rng.uniform([-2, -1, -1, -1], [1, 1, 1, 2])
        otg, inp, traj = rk.Ruckig(1), rk.InputParameter(1), rk.Trajectory(1)
        inp.current_position, inp.target_position = [0.0], [d]
        inp.max_velocity, inp.max_acceleration, inp.max_jerk = [v], [a], [j]
        otg.calculate(inp, traj)
        assert tc.jerk_time(d, v, a, j) == pytest.approx(traj.duration, rel=1e-6)


def test_jerk_time_tends_to_the_trapezoid():
    assert tc.jerk_time(1.0, 0.45, 0.9, 1e6) == pytest.approx(tc.trapezoid_time(1.0, 0.45, 0.9), rel=1e-5)


def test_back_calculation_settles_the_excess():
    """Stuck with a constant error: raw - limit converges to Ki e Tt."""
    pid = tc.BackCalcPid(0.1, i_max=1e9)
    for _ in range(300):
        out = pid.update(5.0, 1.0, 0.02)
    assert out == 1.0
    raw = pid.kp * 4.0 + pid.i
    assert raw - 1.0 == pytest.approx(pid.ki * 4.0 * 0.1, rel=1e-6)


def test_care_closed_form_and_scipy():
    A, B = tc.lateral_model(0.2)
    Q, R = tc.bryson()
    K, P = tc.care(A, B, Q, R)
    k1 = math.sqrt(Q[0, 0] / R[0, 0])
    assert K[0] == pytest.approx([k1, math.sqrt(Q[1, 1] / R[0, 0] + 0.4 * k1)])
    assert np.allclose(A.T @ P + P @ A - P @ B @ np.linalg.solve(R, B.T @ P) + Q, 0, atol=1e-8)
    linalg = pytest.importorskip("scipy.linalg")
    assert np.allclose(P, linalg.solve_continuous_are(A, B, Q, R))
    Ad, Bd = tc.lateral_model(0.2, 0.1)
    assert np.allclose(tc.dare(Ad, Bd, Q, R)[1], linalg.solve_discrete_are(Ad, Bd, Q, R))


def test_pure_pursuit_is_an_lqr_without_heading_weight():
    v, L = 0.37, 0.42
    K, _ = tc.care(*tc.lateral_model(v), np.diag([4 * v * v / L ** 4, 1e-13]), np.eye(1))
    assert K[0] == pytest.approx([2 * v / L ** 2, 2 * v / L], rel=1e-5)


def test_unconstrained_mpc_is_lqr():
    A, B = tc.lateral_model(0.5, 0.1)
    Q, R = tc.bryson()
    K, P, _ = tc.dare(A, B, Q, R)
    for N in (1, 5, 25):
        mpc = tc.LinearMpc(A, B, Q, R, N, 1e3, [np.inf, np.inf], P)
        x = np.array([0.03, -0.1])
        assert mpc(x)[0] == pytest.approx(-(K @ x)[0], abs=1e-5)


def test_qp_against_osqp():
    osqp, sp = pytest.importorskip("osqp"), pytest.importorskip("scipy.sparse")
    rng = np.random.default_rng(0)
    for _ in range(10):
        M = rng.normal(size=(8, 8))
        H, q, G = M @ M.T + 0.5 * np.eye(8), rng.normal(size=8) * 5, rng.normal(size=(12, 8))
        lo, hi = -rng.uniform(0.1, 1, 12), rng.uniform(0.1, 1, 12)
        z, _ = tc.solve_qp(H, q, G, lo, hi, rho=3.0, iters=20000, eps=1e-9)
        m = osqp.OSQP()
        m.setup(sp.csc_matrix(np.triu(H)), q, sp.csc_matrix(G), lo, hi, verbose=False, eps_abs=1e-9, eps_rel=1e-9,
                max_iter=50000)
        assert np.allclose(z, m.solve().x, atol=1e-5)


def test_mpc_keeps_its_limits_and_beats_the_clipped_lqr():
    v, T, N = 0.5, 0.1, 25
    A, B = tc.lateral_model(v, T)
    Q, R = tc.bryson()
    K, P, _ = tc.dare(A, B, Q, R)
    mpc = tc.LinearMpc(A, B, Q, R, N, 0.4, [np.inf, 0.6], P)
    log = tc.drive_error(lambda e: mpc(e)[0], (1.0, 0.0), v, seconds=8)
    lqr = tc.drive_error(lambda e: -(K @ e)[0], (1.0, 0.0), v, seconds=8)
    assert np.abs(log[:, 1]).max() < 0.6 + 1e-3 and np.abs(log[:, 2]).max() <= 0.4
    assert log[:, 0].min() > -0.01 and lqr[:, 0].min() < -0.1


def test_nonlinear_mpc_agrees_with_lqr_for_small_errors():
    v, T, N = 0.5, 0.1, 15
    A, B = tc.lateral_model(v, T)
    Q, R = tc.bryson()
    K, P, _ = tc.dare(A, B, Q, R)
    nmpc = tc.NonlinearMpc(v, T, N, np.diag(Q), R[0, 0], 0.4, np.diag(P))
    x = np.array([0.002, 0.003])
    assert nmpc(x) == pytest.approx(-(K @ x)[0], rel=0.1)        # the terminal weight here is only diagonal


def test_computed_torque_gives_linear_error_dynamics():
    q, qd = np.array([0.4, -0.3]), np.array([1.0, 0.7])
    ref = (np.array([0.5, 0.0]), np.array([0.8, 0.2]), np.array([1.0, -2.0]))
    tau = tc.computed_torque(q, qd, ref, 20.0)
    M, C, g = tc.planar_2r(q, qd, **tc.TWO_R)
    qdd = np.linalg.solve(M, tau - C @ qd - g)
    assert np.allclose(ref[2] - qdd + 40 * (ref[1] - qd) + 400 * (ref[0] - q), 0, atol=1e-9)


def test_computed_torque_tracks_better_than_pd():
    pd = tc.simulate_arm(lambda q, qd, r: tc.joint_pd(q, qd, r, 20.0), 2.0)
    ct = tc.simulate_arm(lambda q, qd, r: tc.computed_torque(q, qd, r, 20.0), 2.0)
    assert np.abs(ct[250:]).max() < 0.02 * np.abs(pd[250:]).max()


def test_lqr_keeps_away_from_minus_one():
    """Kalman's inequality |1 + L| >= 1, hence at least 60 deg of phase margin."""
    rng = np.random.default_rng(3)
    for _ in range(20):
        A, B = rng.normal(size=(3, 3)), rng.normal(size=(3, 1))
        K, _ = tc.care(A, B, np.diag(rng.uniform(0.1, 5, 3)), np.array([[rng.uniform(0.1, 5)]]))
        pm, _, dist, _ = tc.loop_margins(A, B, K)
        assert dist > 1 - 1e-6 and abs(pm) > math.radians(60) - 1e-3
    A, B = tc.lateral_model(0.2)
    pm, delay, _, wc = tc.loop_margins(A, B, np.array([[2 * 0.2 / 0.09, 2 * 0.2 / 0.3]]))
    assert pm == pytest.approx(1.144, abs=1e-3)                 # Pure Pursuit, lesson 16.5
    assert 0.3 / (0.2 * delay) == pytest.approx(1.92, abs=0.01)


def test_terminal_cost_replaces_the_horizon():
    A, B = tc.lateral_model(0.5, 0.1)
    Q, R = tc.bryson()
    K, P, _ = tc.dare(A, B, Q, R)
    for N in (1, 3, 10):
        m = tc.LinearMpc(A, B, Q, R, N, np.inf, [np.inf, np.inf], P)
        assert np.linalg.solve(m.H, m.F)[0] == pytest.approx(K[0], rel=1e-6)
    m = tc.LinearMpc(A, B, Q, R, 1, np.inf, [np.inf, np.inf], np.zeros((2, 2)))
    Kn = np.linalg.solve(m.H, m.F)
    assert np.abs(np.linalg.eigvals(A - B @ Kn)).max() == pytest.approx(1.0)


def test_soft_limits_are_exact_above_the_largest_multiplier():
    A, B = tc.lateral_model(0.5, 0.1)
    Q, R = tc.bryson()
    _, P, _ = tc.dare(A, B, Q, R)
    mpc = tc.LinearMpc(A, B, Q, R, 25, 0.4, [np.inf, 0.6], P)
    x0 = np.array([1.5, -0.5])
    U, dual = tc.state_duals(mpc, x0)
    soft, s, _ = tc.soft_mpc(mpc, x0, 1.05 * dual.max())
    assert s.max() < 1e-3 and np.abs(soft - U).max() < 1e-2
    assert tc.soft_mpc(mpc, x0, 0.8 * dual.max())[1].max() > 0.01
    U, s, _ = tc.soft_mpc(mpc, np.array([0.3, 0.9]), 1e4)       # hard limits have no solution here
    assert U[0] == pytest.approx(-0.4, abs=1e-6) and s.max() == pytest.approx(0.9 - 0.6 - 0.04, abs=1e-3)


def test_pd_with_gravity_loses_energy_and_stops_on_target():
    target = np.radians([60.0, 30.0])
    e, V = tc.regulate(target, 20.0, seconds=2.0)
    assert np.abs(e).max() < 1e-6 and np.diff(V).max() < 1e-9
    e, _ = tc.regulate(target, 20.0, gravity=False, seconds=2.0)
    m = np.diag(tc.planar_2r(np.array([0.0, math.pi / 2]), np.zeros(2), **tc.TWO_R)[0])
    assert m * 400 * e == pytest.approx(tc.planar_2r(target - e, np.zeros(2), **tc.TWO_R)[2], rel=1e-3)


def test_model_error_bound_is_close_to_the_simulated_peak():
    heavy = dict(tc.TWO_R, m2=tc.TWO_R["m2"] * 1.3)
    _, bound = tc.model_error_bound(40.0, heavy)
    e = tc.simulate_arm(lambda q, qd, r: tc.computed_torque(q, qd, r, 40.0), seconds=2.0, plant=heavy)[250:]
    assert np.abs(e).max(0) == pytest.approx(bound, rel=0.05)


@pytest.mark.parametrize("d", [0.005, 0.05, 0.2, 1.0])
def test_quintic_has_the_least_jerk(d):
    """Any admissible bump added to the quintic raises the integral of jerk^2."""
    T, t = 2.0, np.linspace(0, 2.0, 4001)
    c = tc.boundary_poly([0, 0, 0], [d, 0, 0], T)
    jerk = tc.poly_eval(c, t, 3)
    base = np.trapezoid(jerk ** 2, t) if hasattr(np, "trapezoid") else np.trapz(jerk ** 2, t)
    assert base == pytest.approx(720 * d * d / T ** 5, rel=1e-3)
    bump = np.poly1d([1, 0]) ** 3 * np.poly1d([-1, T]) ** 3 * np.poly1d([1, 0.3])
    extra = 0.1 * d * np.polyval(np.polyder(bump, 3), t)
    assert ((jerk + extra) ** 2).mean() > (jerk ** 2).mean()
