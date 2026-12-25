import math

import numpy as np
import pytest

import amr_lowlevel_lab as low
import amr_upgrades_lab as up
from manipulator_dls_ik import skid_steer_equilibrium, slip_factor


# --- ICR model -------------------------------------------------------------------------------------------------
def test_icr_matrix_reduces_to_differential_drive_and_inverts_treads():
    v, vy, w = up.icr_matrix(up.L / 2, -up.L / 2, 0.0) @ (0.2, 0.3)
    assert (v, vy, w) == pytest.approx((0.25, 0.0, 0.1 / up.L))
    icr = (0.16, -0.15, 0.03)
    assert up.icr_matrix(*icr) @ up.treads(0.3, 0.8, icr) == pytest.approx([0.3, -0.03 * 0.8, 0.8])


def test_icr_is_constant_under_coulomb_friction_whatever_the_twist():
    ref = up.steady_icr(0.0, 0.3)
    for v, w in ((0.3, 0.3), (0.3, -1.0), (0.4, 2.0)):
        assert up.steady_icr(v, w) == pytest.approx(ref, abs=1e-6)
    even = up.steady_icr(loads=up.wheel_loads(0.0))
    assert (even[0] - even[1]) / up.L == pytest.approx(slip_factor(up.B, up.L), abs=1e-3)
    assert even[2] == pytest.approx(0.0, abs=1e-6)


def test_plant_turns_like_the_quasi_static_balance_when_slow_and_stiff():
    p = up.SkidPlant(dt=0.0005, v_s=0.002)
    ul, ur = up.treads(0.05, 0.4, up.steady_icr())
    for _ in range(3000):
        p.step(ul, ur)
    want = skid_steer_equilibrium([ul / up.R, ur / up.R] * 2, up.WHEELS, up.LOADS, up.R)
    assert (p.v, p.vy, p.w) == pytest.approx(tuple(want), abs=6e-3)


def test_move_is_the_se2_exponential():
    pose = up.move((1.0, 2.0, 0.5), (0.3, 0.1, 0.8), 0.5)
    fine = np.array([1.0, 2.0, 0.5])
    for _ in range(20000):
        c, s = math.cos(fine[2] + 1e-5), math.sin(fine[2] + 1e-5)
        fine += 2.5e-5 * np.array([c * 0.3 - s * 0.1, s * 0.3 + c * 0.1, 0.8])
    assert pose == pytest.approx(fine, abs=1e-5)


def test_fit_icr_recovers_the_parameters_of_a_kinematic_robot():
    true, dt = np.array([0.17, -0.155, 0.02]), 0.02
    u = up.excitation(3, 20.0)
    poses = [np.zeros(3)]
    for k in u:
        poses.append(up.move(poses[-1], up.icr_matrix(*true) @ k, dt))
    p, sd = up.fit_icr(u, np.array(poses), dt)
    assert p == pytest.approx(true, abs=2e-4) and (sd > 0).all()


def test_fit_delay_recovers_scale_delay_and_bias():
    rng, dt = np.random.default_rng(0), 0.02
    t = np.arange(3000) * dt
    rate = lambda s: np.sin(1.3 * s) + 0.5 * np.sin(3.1 * s + 1)
    k, tau, bias = up.fit_delay(1.4 * rate(t - 0.031) + rng.normal(0, 0.02, t.size), rate(t) + 0.02, dt)
    assert (k, tau, bias) == pytest.approx((1.4, 0.031, 0.02), abs=3e-3)


def test_read_bag_round_trip(tmp_path):
    pytest.importorskip("rosbags")
    from rosbags.rosbag2 import Writer
    from rosbags.typesys import Stores, get_typestore
    store = get_typestore(Stores.ROS2_HUMBLE)
    T = store.types
    true, u, dt = np.array([0.165, -0.16, 0.01]), up.excitation(1, 20.0), 0.02
    pose, angle = np.zeros(3), np.zeros(2)
    with Writer(tmp_path / "run", version=8) as w:
        odom = w.add_connection("/ground_truth/odom", "nav_msgs/msg/Odometry", typestore=store)
        joints = w.add_connection("/joint_states", "sensor_msgs/msg/JointState", typestore=store)
        for k in range(len(u) + 1):
            ns = round(k * dt * 1e9)
            head = T["std_msgs/msg/Header"](T["builtin_interfaces/msg/Time"](ns // 10**9, ns % 10**9), "odom")
            js = T["sensor_msgs/msg/JointState"](head, ["left_wheel_joint", "right_wheel_joint"], angle.copy(), np.zeros(0), np.zeros(0))
            quat = T["geometry_msgs/msg/Quaternion"](0.0, 0.0, math.sin(pose[2] / 2), math.cos(pose[2] / 2))
            p = T["geometry_msgs/msg/Pose"](T["geometry_msgs/msg/Point"](pose[0], pose[1], 0.0), quat)
            zero = T["geometry_msgs/msg/Vector3"](0.0, 0.0, 0.0)
            od = T["nav_msgs/msg/Odometry"](head, "base_link", T["geometry_msgs/msg/PoseWithCovariance"](p, np.zeros(36)),
                                            T["geometry_msgs/msg/TwistWithCovariance"](T["geometry_msgs/msg/Twist"](zero, zero), np.zeros(36)))
            w.write(joints, ns, store.serialize_cdr(js, "sensor_msgs/msg/JointState"))
            w.write(odom, ns, store.serialize_cdr(od, "nav_msgs/msg/Odometry"))
            if k < len(u):
                pose, angle = up.move(pose, up.icr_matrix(*true) @ u[k], dt), angle + u[k] * dt / up.R
    assert up.fit_icr(*up.read_bag(tmp_path / "run"))[0] == pytest.approx(true, abs=5e-4)


# --- estimator -------------------------------------------------------------------------------------------------
def test_filter_jacobian_matches_finite_differences():
    f = up.SkidEkf(up.ICR)
    x0 = np.array([0.3, -0.2, 0.7, 0.25, 0.01, 0.02, 0.05])

    def g(x):
        f.x = x.copy()
        f.predict(0.8, 0.3, 0.02)
        return f.x.copy()
    want = np.stack([(g(x0 + h) - g(x0 - h)) / 2e-6 for h in 1e-6 * np.eye(7)], axis=1)
    f.P = np.eye(7)
    f.x = x0.copy()
    base = np.diag([0, 0, (f.q_th * 0.02) ** 2, f.q_v ** 2 * 0.02, 2e-10, 0, 2e-6])
    f.predict(0.8, 0.3, 0.02)
    assert f.P - base == pytest.approx(want @ want.T, abs=2e-3)


@pytest.mark.parametrize("mode", ["gate", "adapt"])
def test_filter_ignores_wheels_that_spin_while_the_robot_stands(mode):
    f, free = up.SkidEkf(up.ICR, mode), up.SkidEkf(up.ICR, "plain")
    for k in range(150):                                    # 1 s of spinning; the gate reopens by itself after 1.8 s
        u = np.array([0.3, 0.3]) if k >= 100 else np.zeros(2)
        for g in (f, free):
            g.predict(0.0, 0.0, 0.02)
            g.tread(u, up.tread_noise(u, g.icr, 0.02))
    assert abs(f.x[0]) < 0.01 and free.x[0] > 0.2


def test_mpc_respects_the_wheel_box_and_tracks_a_line():
    mpc = up.TreadMpc(up.icr_matrix(*up.ICR), 0.35, 1.2, 0.3)
    path = np.column_stack([np.linspace(0, 6, 301), np.zeros(301), np.zeros(301)])
    pose, u, seen = np.array([0.0, 0.2, 0.0]), np.zeros(2), []
    for _ in range(80):
        ref, _ = up.reference(path, path[:, 0], pose, 0.3, mpc.N, mpc.T, 0)
        new = mpc(pose, u, ref)
        assert np.abs(new).max() <= 0.35 + 1e-9 and np.abs(new - u).max() <= 0.12 + 5e-3
        u = new
        pose = up.move(pose, up.icr_matrix(*up.ICR) @ u, 0.1)
        seen.append(abs(pose[1]))
    assert seen[-1] < 5e-3


def test_time_to_collision_against_brute_force():
    rng = np.random.default_rng(1)
    t = np.linspace(0, 40, 400001)
    for _ in range(20):
        p, v = rng.uniform(-3, 3, 2), rng.uniform(-1, 1, 2)
        d = np.hypot(p[0] - t * v[0], p[1] - t * v[1])
        hit = np.nonzero(d <= 0.4)[0]
        want, got = (t[hit[0]] if len(hit) else math.inf), up.time_to_collision(p, v, 0.4)
        assert (got > 39 and math.isinf(want)) or got == pytest.approx(want, abs=2e-3)


def test_each_upgrade_lowers_the_odometry_error_in_the_loop():
    err = [up.closed_loop((kind, "rpp", 0, ()))[0] for kind in ("euler", "spin", "imu", "icr")]
    assert err[0] > 1.0 and err[1] < 0.1 and err[3] < err[2] < err[1]


# --- low level -------------------------------------------------------------------------------------------------
def test_battery_compensation_restores_the_full_battery_response():
    target = low.trapezoid(4.0, 0.8 / low.R)                # inside what an empty battery can still reach
    full = low.run(target, low.AccelFF())[2]
    empty = low.run(target, low.AccelFF(), voltage=lambda t: low.V_EMPTY, comp=True)[2]
    raw = low.run(target, low.AccelFF(), voltage=lambda t: low.V_EMPTY)[2]
    assert np.abs(empty - full).max() < 0.02 < 0.5 < np.abs(raw - full).max()


def test_contour_error_is_orthogonal_and_ignores_pure_delay():
    ref, delta = np.array([3.0, 6.0, 3.0, 6.0]), np.array([0.1, -0.2, 0.3, 0.05])
    assert low.contour_error(delta, ref) @ ref == pytest.approx(0.0, abs=1e-12)
    assert low.contour_error(0.05 * ref, ref) == pytest.approx(np.zeros(4), abs=1e-12)


def test_cross_coupling_restores_the_heading_after_a_bump():
    bump = lambda i, t: 0.3 if i in (0, 2) and 3.0 <= t < 3.5 else 0.0
    ref, gains = np.full(4, 5.0), (0.92, 1.05, 0.95, 1.08)
    off, on = (np.abs(low.follow(ref, kc, gains, bump)[-50:, 0]).mean() for kc in (0.0, 4.0))
    assert on < 0.05 * off


def test_response_time_textbook_example():
    rows = low.response_time([("a", 1.0, 4.0), ("b", 2.0, 6.0), ("c", 3.0, 13.0)])
    assert [r for _, r, _ in rows] == [1.0, 3.0, 10.0] and all(ok for *_, ok in rows)
    assert not low.response_time([("a", 3.0, 4.0), ("b", 2.0, 6.0)])[1][2]
