"""Tests for chapter 13. Optional parts are skipped when their library is missing:
ahrs, small_gicp (PyPI), mujoco with repo B, and robot_localization (ROS 2 Humble)."""
import html
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import pytest

HERE = Path(__file__).parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
import diff_drive as c1  # noqa: E402
import estimation_ekf2d as e  # noqa: E402
from se3_quaternion_slerp import exp_so3, log_so3, matrix_from_quat, quat_from_matrix  # noqa: E402

G = e.G


def random_cov(rng, n, scale=1.0):
    a = rng.normal(size=(n, n))
    return scale * (a @ a.T + 0.1 * np.eye(n))


# ------------------------------------------------------------------ Kalman filter
def test_kf_equals_product_of_gaussians():
    m, P = 2.5, 0.05
    x, Pn, _, _ = e.kf_update(np.array([m]), np.array([[P]]), np.array([2.6]), np.eye(1), np.array([[0.01]]))
    info = 1 / P + 1 / 0.01
    assert Pn[0, 0] == pytest.approx(1 / info)
    assert x[0] == pytest.approx((m / P + 2.6 / 0.01) / info)


def test_kf_equals_weighted_least_squares():
    """The update minimizes |x - m|^2_P + |z - H x|^2_R, for any H."""
    rng = np.random.default_rng(0)
    P, R, H, m, z = random_cov(rng, 5), random_cov(rng, 3), rng.normal(size=(3, 5)), rng.normal(size=5), rng.normal(size=3)
    x, Pn, _, nis = e.kf_update(m, P, z, H, R)
    A = np.linalg.inv(P) + H.T @ np.linalg.inv(R) @ H
    assert np.allclose(Pn, np.linalg.inv(A))
    assert np.allclose(x, np.linalg.solve(A, np.linalg.inv(P) @ m + H.T @ np.linalg.inv(R) @ z))
    r = z - H @ x
    assert nis == pytest.approx((x - m) @ np.linalg.solve(P, x - m) + r @ np.linalg.solve(R, r))


def test_joseph_survives_float32_and_short_form_does_not():
    assert e.covariance_run(True, np.float32)[0] is None
    assert e.covariance_run(False, np.float32)[0] is not None
    good, single = e.covariance_run(True, np.float64)[1], e.covariance_run(True, np.float32)[1]
    assert np.linalg.eigvalsh(single.astype(float))[0] == pytest.approx(np.linalg.eigvalsh(good)[0], rel=0.02)


# ------------------------------------------------------------------ 2D EKF
def test_ekf_jacobians():
    f = e.Ekf2D()
    x0 = np.array([0.3, -0.2, 0.7, 0.35, -1.1, 0.02, 0.04])

    def step(x):
        f.x = x.copy()
        f.predict(0.05)
        return f.x

    J = e.numeric_jacobian(step, x0)
    P0 = random_cov(np.random.default_rng(1), 7, 1e-3)
    f.x, f.P = x0.copy(), P0
    f.predict(0.05)
    # The code uses the chord, not sinc: the numeric Jacobian is of the same function.
    assert np.allclose(f.P, J @ P0 @ J.T + np.diag(f.q * 0.05), atol=1e-9)


def test_ekf_prediction_is_close_to_the_exact_arc():
    f = e.Ekf2D()
    f.x = np.array([0, 0, 0.3, 0.2, 0.5, 0, 0.0])
    f.predict(0.02)
    dl, dr = (0.2 - 0.5 * c1.L / 2) * 0.02, (0.2 + 0.5 * c1.L / 2) * 0.02
    assert np.allclose(f.x[:3], c1.odom_step((0, 0, 0.3), dl, dr), atol=1e-7)


def test_ekf_beats_dead_reckoning_and_is_consistent():
    rows = [e.fusion_run((s, True)) for s in range(2)]
    pos = {k: np.mean([r[k][0] for r in rows]) for k in rows[0]}
    assert pos["EKF"] < 0.1 * pos["encoder"] and pos["EKF"] < 0.1 * pos["raw gyro"]
    assert pos["EKF"] < pos["EKF, no scale state"] and pos["EKF"] < pos["EKF, no gate"]
    assert np.mean([r["EKF"][4] for r in rows]) < 7.8                        # 95 % of chi-square, 3 dof
    assert math.degrees(rows[0]["EKF"][5]) == pytest.approx(0.8, abs=0.05)   # bias
    assert rows[0]["EKF"][7] >= 20                                           # the 0.5 s slip is rejected


def test_twist_covariance_monte_carlo():
    rng, dt, n = np.random.default_rng(0), 0.02, 400000
    dl, dr = 0.0029, 0.0051
    # Quantization: difference of two floor() errors, each uniform over one tick.
    q = lambda: (rng.uniform(0, 1, n) - rng.uniform(0, 1, n)) * e.TICK         # noqa: E731
    l, r = (d + rng.normal(0, math.sqrt(1e-5 * d), n) + q() for d in (dl, dr))
    C = np.cov((l + r) / 2 / dt, (r - l) / c1.L / dt)
    assert np.allclose(C, e.twist_covariance(dl, dr, dt, 1e-5), rtol=0.02)


# ------------------------------------------------------------------ UKF
def test_unscented_is_exact_for_linear_and_better_for_polar():
    rng = np.random.default_rng(2)
    A, b, P = rng.normal(size=(2, 4)), rng.normal(size=2), random_cov(rng, 4)
    m, C, X = e.unscented(lambda x: A @ x + b, np.ones(4), P)
    assert np.allclose(m, A.sum(axis=1) + b) and np.allclose(C, A @ P @ A.T) and np.allclose(X, P @ A.T)
    s = math.radians(15)
    m, _, _ = e.unscented(lambda p: np.array([p[0] * math.cos(p[1]), p[0] * math.sin(p[1])]),
                          np.array([1, math.pi / 2]), np.diag([0.02 ** 2, s ** 2]))
    assert m[1] == pytest.approx(math.exp(-s * s / 2), abs=2e-4)


def test_ukf_update_equals_kf_when_linear():
    rng = np.random.default_rng(3)
    P, R, H, x, z = random_cov(rng, 4), random_cov(rng, 2), rng.normal(size=(2, 4)), rng.normal(size=4), rng.normal(size=2)
    a = e.kf_update(x, P, z, H, R)
    b = e.ukf_update(x, P, z, lambda y: H @ y, R)
    assert np.allclose(a[0], b[0]) and np.allclose(a[1], b[1])


# ------------------------------------------------------------------ ESKF and IMU filters
def test_eskf_jacobians():
    rng = np.random.default_rng(4)
    f = e.AttitudeEskf(exp_so3([0.3, -0.5, 0.9]))
    f.b = np.array([0.01, 0.02, -0.03])
    w, dt = np.array([0.4, -0.7, 0.2]), 0.01

    def error_after_step(err):
        """Propagate truth = nominal * Exp(dtheta), bias = b + db, and measure the new error."""
        R1 = f.R @ exp_so3(err[:3]) @ exp_so3((w - f.b - err[3:]) * dt)
        return np.append(log_so3((f.R @ exp_so3((w - f.b) * dt)).T @ R1), err[3:])

    F = e.numeric_jacobian(error_after_step, np.zeros(6))
    P0 = random_cov(rng, 6, 1e-3)
    f.P, R0, b0 = P0, f.R.copy(), f.b.copy()
    f.predict(w, dt, 0.0, 0.0)
    assert np.allclose(f.P, F @ P0 @ F.T, atol=1e-6)       # Jr(w dt) is taken as I: error O(dt^2)

    H = e.numeric_jacobian(lambda d: (R0 @ exp_so3(d)).T @ np.array([0, 0, G]), np.zeros(3))
    from se3_quaternion_slerp import hat
    assert np.allclose(H, hat(R0.T @ np.array([0, 0, G])), atol=1e-6)

    d = np.array([0.02, -0.03, 0.01])                       # reset: error seen from the corrected attitude
    J = e.numeric_jacobian(lambda t: log_so3(exp_so3(d).T @ exp_so3(d + t)), np.zeros(3))
    assert np.allclose(J, np.eye(3) - hat(0.5 * d), atol=3e-4)
    assert np.allclose(b0, f.b)


def test_eskf_through_vertical_pitch():
    f, R, b = e.AttitudeEskf(sigma_th=0.3), np.eye(3), np.array([0.02, -0.01, 0.015])
    for _ in range(1500):
        R = R @ exp_so3([0, 0.005, 0])
        f.predict(np.array([0, 0.5, 0]) + b, 0.01, 0.003, 1e-5)
        f.gravity(R.T @ np.array([0, 0, G]), 0.05)
    assert np.degrees(np.arccos(np.clip(f.R[2] @ R[2], -1, 1))) < 0.05
    assert np.allclose(f.b, b, atol=2e-3)


def test_madgwick_gradient():
    q, a = quat_from_matrix(exp_so3([0.2, -0.4, 1.0])), np.array([0.1, 0.3, 0.9])
    a = a / np.linalg.norm(a)
    cost = lambda s: np.array([0.5 * np.sum((e.up_in_body(s) - a) ** 2)])       # noqa: E731
    g = e.numeric_jacobian(cost, q)[0]
    step = (e.madgwick_step(q, np.zeros(3), a, 1e-6, beta=1.0) - q) / 1e-6       # = -g/|g|, tangent part
    g = g / np.linalg.norm(g)
    assert np.allclose(step, -(g - (g @ q) * q), atol=1e-4)
    assert np.allclose(e.up_in_body(q), matrix_from_quat(q)[2])


def test_complementary_bias_error_is_bias_times_tau():
    ang, b = np.zeros(2), math.radians(0.5)
    for _ in range(2000):
        ang = e.complementary_step(ang, np.array([b, 0, 0]), np.array([0, 0, G]), 0.01, tau=1.0)
    assert ang[0] == pytest.approx(b * 1.0, rel=1e-6)


def test_filters_match_ahrs():
    f = pytest.importorskip("ahrs.filters")
    _, g, a, dt = e.imu_data(0, seconds=10)
    md, mh = f.Madgwick(Dt=dt, gain_imu=0.05), f.Mahony(Dt=dt, k_P=1.0, k_I=0.1)
    q = p = np.array([0, 0, 0, 1.0])
    qa = pa = np.array([1.0, 0, 0, 0])
    integral = np.zeros(3)
    for w, s in zip(g, a[1:]):
        q, qa = e.madgwick_step(q, w, s, dt), md.updateIMU(qa, gyr=w, acc=s)
        (p, integral), pa = e.mahony_step(p, integral, w, s, dt), mh.updateIMU(pa, gyr=w, acc=s)
    for ours, theirs in ((q, qa), (p, pa)):
        assert abs(ours @ np.roll(theirs, -1)) > 1 - 1e-12


def test_accelerometer_of_repo_b_reads_specific_force():
    """The simulated IMU of repo B: 0 in free fall, +g upwards at rest, tilted while speeding up."""
    mujoco = pytest.importorskip("mujoco")
    xml = ROOT / "_references/sorting-robot-sim/models/robot/robot.xml"
    if not xml.exists():
        pytest.skip("repo B not cloned")
    spec = mujoco.MjSpec.from_file(str(xml))
    floor = spec.worldbody.add_geom()
    floor.type, floor.size = mujoco.mjtGeom.mjGEOM_PLANE, [20, 20, 0.1]
    m = spec.compile()
    m.opt.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST                 # as in warehouse.xml:3
    d = mujoco.MjData(m)
    accel = lambda: d.sensor("accel").data.copy()                              # noqa: E731
    d.qpos[2] = 1.0
    mujoco.mj_forward(m, d)
    assert np.linalg.norm(accel()) < 0.05                                      # falling
    d.qpos[2] = 0.0
    for _ in range(2000):
        mujoco.mj_step(m, d)
    assert np.allclose(accel(), [0, 0, 9.81], atol=0.05)                       # standing
    v0, samples = d.qvel[0], []
    for k in range(500):                                                       # 0.8 m/s^2 for 1 s
        d.actuator("wheel_l").ctrl = d.actuator("wheel_r").ctrl = (k + 1) * m.opt.timestep * 0.8 / 0.085
        mujoco.mj_step(m, d)
        samples.append(accel())
    a = np.mean(samples[200:], axis=0)
    assert a[0] == pytest.approx(0.8, abs=0.05) and a[2] == pytest.approx(9.81, abs=0.1)
    assert d.qvel[0] - v0 > 0.6
    assert math.degrees(e.tilt_from_acc(a)[1]) == pytest.approx(-4.66, abs=0.3)  # the robot is level


# ------------------------------------------------------------------ integration
def test_orders_of_the_integrators():
    v, w = lambda t: 0.2 + 0.1 * math.sin(2 * t), lambda t: 0.4 + 1.2 * math.sin(1.3 * t)
    ref = e.integrate(e.rk4, v, w, 7.0, 7000)
    for step, order in ((e.euler, 1), (e.rk2, 2), (e.rk4, 4)):
        a, b = (np.hypot(*(e.integrate(step, v, w, 7.0, n) - ref)[:2]) for n in (70, 140))
        assert math.log2(a / b) == pytest.approx(order, abs=0.25)


# ------------------------------------------------------------------ scan matching
def test_fit_rigid_is_optimal():
    rng = np.random.default_rng(6)
    p = rng.normal(size=(30, 2))
    q = e.move((0.4, -0.3, 2.5), p) + rng.normal(0, 0.05, (30, 2))
    T = e.fit_rigid(p, q)
    cost = lambda t: np.array([np.sum((e.move(t, p) - q) ** 2)])                # noqa: E731
    assert np.allclose(e.numeric_jacobian(cost, T, 1e-5), 0, atol=1e-6)
    assert cost(T)[0] < cost(T + [0, 0, 0.01])[0]


@pytest.mark.parametrize("method", e.METHODS)
def test_registration(method):
    q, p = e.scan_pair(e.TRUE_MOVE, 1)
    T, _ = e.match(method, p, q, (0, 0, 0))
    d, a = e.pose_error(T, e.TRUE_MOVE)
    assert d < 0.015 and a < math.radians(0.3)


def test_corridor_is_degenerate():
    walls = np.array([(-20.0, -1.0, 20.0, -1.0), (-20.0, 1.0, 20.0, 1.0)])
    q, p = e.scan_pair((0.3, 0, 0), 0, walls=walls)
    T, _, H = e.register(p, q, (0, 0, 0), "plane")
    lam, U = np.linalg.eigh(H / len(p))
    assert T[0] < 0.1                                        # the true motion was 0.3 m along the corridor
    assert lam[0] < 0.05 * lam[1] and abs(U[0, 0]) > 0.99


def test_registration_matches_small_gicp():
    lib = pytest.importorskip("small_gicp")
    q, p = e.scan_pair(e.TRUE_MOVE, 0)
    rng = np.random.default_rng(0)

    def extrude(c):                                          # the library is 3D: stack the scan along z
        c = np.concatenate([np.c_[c, np.full(len(c), z)] for z in np.arange(0, 0.31, 0.05)])
        return c + rng.normal(0, 1e-4, c.shape)

    Q, P = extrude(q), extrude(p)
    for name, kind in (("PLANE_ICP", "plane"), ("GICP", "gicp")):
        T = lib.align(Q, P, registration_type=name, downsampling_resolution=0.03, max_correspondence_distance=1.0).T_target_source
        ours = e.register(p, q, (0, 0, 0), kind)[0]
        assert np.hypot(*(T[:2, 3] - ours[:2])) < 0.006
        assert abs(math.atan2(T[1, 0], T[0, 0]) - ours[2]) < math.radians(0.2)


# ------------------------------------------------------------------ robot_localization
def chapter_config():
    """The ekf.yaml printed in lesson 13.5, so the book never shows a config that was not run."""
    text = (ROOT / "site_src/body/bai/robot-localization.html").read_text(encoding="utf-8")
    block = re.search(r'<span class="filename">ekf\.yaml.*?<code>(.*?)</code>', text, re.S)[1]
    return html.unescape(re.sub(r"<[^>]+>", "", block))


@pytest.fixture(scope="module")
def ekf_node(tmp_path_factory):
    pytest.importorskip("rclpy")
    prefix = shutil.which("ros2") and Path(os.environ.get("AMENT_PREFIX_PATH", "").split(":")[0])
    exe = prefix and prefix / "lib/robot_localization/ekf_node"
    if not exe or not exe.exists():
        pytest.skip("robot_localization not installed")
    cfg = tmp_path_factory.mktemp("rl") / "ekf.yaml"
    cfg.write_text(chapter_config(), encoding="utf-8")
    return exe, cfg


def feed(ekf_node, domain, gyro, var_enc, var_gyro, slip=False, seconds=3.0):
    """Drive the real node: encoder says 0.2 m/s straight, the gyro reads `gyro`. Returns the last output.
    slip: during the last 0.5 s the right wheel spins 0.3 m/s too fast."""
    import rclpy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    env = {**os.environ, "ROS_DOMAIN_ID": str(domain), "ROS_LOCALHOST_ONLY": "1"}
    exe, cfg = ekf_node
    proc = subprocess.Popen([str(exe), "--ros-args", "-r", "__node:=ekf_filter_node", "--params-file", str(cfg)],
                            env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    ctx = rclpy.Context()
    rclpy.init(context=ctx, domain_id=domain)
    node, out = rclpy.create_node("feeder", context=ctx), []
    ex = rclpy.executors.SingleThreadedExecutor(context=ctx)
    ex.add_node(node)
    try:
        po, pi = node.create_publisher(Odometry, "/odom", 10), node.create_publisher(Imu, "/imu/data", 10)
        node.create_subscription(Odometry, "/odometry/filtered", out.append, 10)
        limit = time.monotonic() + 10
        while not (po.get_subscription_count() and pi.get_subscription_count()):
            ex.spin_once(timeout_sec=0.05)
            assert time.monotonic() < limit, "ekf_node did not subscribe"
        t0, n = time.monotonic(), int(seconds * 50)
        for k in range(n):
            bad = slip and k >= n - 25
            o, i = Odometry(), Imu()
            o.header.stamp = i.header.stamp = node.get_clock().now().to_msg()
            o.header.frame_id, o.child_frame_id, i.header.frame_id = "odom", "base_footprint", "base_footprint"
            o.twist.twist.linear.x = 0.35 if bad else 0.2
            o.twist.twist.angular.z = 0.3 / c1.L if bad else 0.0
            i.angular_velocity.z = gyro
            o.twist.covariance[0] = o.twist.covariance[7] = 1e-3
            o.twist.covariance[35], i.angular_velocity_covariance[8] = var_enc, var_gyro
            i.orientation_covariance[0] = -1.0
            po.publish(o)
            pi.publish(i)
            while (left := t0 + (k + 1) * 0.02 - time.monotonic()) > 0:
                ex.spin_once(timeout_sec=left)
        return out[-1]
    finally:
        ex.shutdown(timeout_sec=1)
        node.destroy_node()
        rclpy.shutdown(context=ctx)
        proc.send_signal(signal.SIGINT)
        proc.wait(10)


@pytest.mark.parametrize("case, var_enc, var_gyro, weight", [
    (0, 1e-2, 1e-2, 0.5), (1, 1e-2, 9e-6, 1e-2 / (1e-2 + 9e-6)), (2, 1e-2, 0.0, 1.0)])
def test_ekf_node_lets_the_gyro_bias_through(ekf_node, case, var_enc, var_gyro, weight):
    m = feed(ekf_node, 60 + case, 0.014, var_enc, var_gyro)
    assert m.header.frame_id == "odom" and m.child_frame_id == "base_footprint"
    assert m.twist.twist.angular.z == pytest.approx(0.014 * weight, abs=2e-5)
    if var_gyro == 0.0:                                      # zero is not "unknown": it becomes 1e-9
        assert m.twist.covariance[35] == pytest.approx(1e-9, rel=0.05)


def test_ekf_node_needs_the_gate_against_wheel_slip(ekf_node, tmp_path):
    """Covariances are fixed numbers in the messages, so nothing is reweighted by itself during a slip."""
    exe, cfg = ekf_node
    gated = feed((exe, cfg), 63, 0.0, 1e-2, 9e-6, slip=True)
    text = cfg.read_text(encoding="utf-8")
    assert "odom0_twist_rejection_threshold" in text
    bare = tmp_path / "bare.yaml"
    bare.write_text("\n".join(s for s in text.splitlines() if "rejection_threshold" not in s) + "\n", encoding="utf-8")
    open_ = feed((exe, bare), 64, 0.0, 1e-2, 9e-6, slip=True)
    assert gated.twist.twist.linear.x == pytest.approx(0.2, abs=0.005)
    assert open_.twist.twist.linear.x == pytest.approx(0.35, abs=0.01)
