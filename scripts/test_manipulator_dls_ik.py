"""Tests for docs/book/02_kinematics_dynamics.md.

numpy only; the comparisons with repo C, xacro and MuJoCo are skipped where those are missing.
"""
import re
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parent))
import ch01_diff_drive as ch01  # noqa: E402
import manipulator_dls_ik as m  # noqa: E402
from se3_quaternion_slerp import log_so3, rpy_from_matrix  # noqa: E402

RNG = np.random.default_rng(2)
SRC = Path(__file__).parents[2] / "_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src"
XACRO = SRC / "arm_description/urdf/arm.urdf.xacro"
NAMES = [f"joint{i}" for i in range(1, 6)]


def random_q(n=50, margin=0.0):
    return RNG.uniform(m.LOWER + margin, m.UPPER - margin, (n, 5))


# ------------------------------------------------------------------ forward kinematics, Jacobians
def test_three_forward_kinematics_agree():
    for q in random_q():
        t = m.frames(q)[1]
        assert np.allclose(m.fk_poe(q), t, atol=1e-12) and np.allclose(m.fk_dh(q), t, atol=1e-12)


@pytest.mark.skipif(not XACRO.exists(), reason="needs _references/")
def test_dimensions_and_limits_are_those_of_repo_c():
    text = XACRO.read_text(encoding="utf-8")
    prop = {k: float(v) for k, v in re.findall(r'property name="(\w+)"\s+value="(-?[\d.]+)"', text)}
    z = [prop["base_h"], prop["shoulder_h"], prop["upper_l"], prop["roll_off"], prop["fore_l"] - prop["roll_off"]]
    assert np.allclose([j[0][2] for j in m.JOINTS], z) and m.TOOL[2] == prop["tool_l"]
    limits = re.findall(r'<limit lower="(-?[\d.]+)" upper="(-?[\d.]+)"', text)[:5]
    assert np.allclose(np.array(limits, float), np.stack([m.LOWER, m.UPPER], 1))


@pytest.mark.skipif(not XACRO.exists() or shutil.which("xacro") is None, reason="needs xacro and _references/")
def test_against_the_kinematics_module_of_repo_c(tmp_path):
    # xacro resolves $(find arm_description) through the ament index: give it a minimal one
    import os
    index = tmp_path / "share/ament_index/resource_index/packages"
    index.mkdir(parents=True)
    (index / "arm_description").touch()
    shutil.copytree(XACRO.parent, tmp_path / "share/arm_description/urdf")
    env = dict(os.environ, AMENT_PREFIX_PATH=f"{tmp_path}:{os.environ.get('AMENT_PREFIX_PATH', '')}")
    run = subprocess.run(["xacro", str(XACRO)], capture_output=True, text=True, env=env)
    if "ament_index_python" in run.stderr:             # xacro from pip, without ROS 2
        pytest.skip("this xacro has no ament_index_python")
    assert run.returncode == 0, run.stderr
    urdf = run.stdout
    sys.path.insert(0, str(SRC / "arm_ibvs"))
    from arm_ibvs.kinematics import Chain, dls_pinv
    chain = Chain(urdf, "base_link", "tool0")
    for q in random_q(20):
        d = dict(zip(NAMES, q))
        assert np.allclose(chain.fk(d), m.frames(q)[1], atol=1e-12)
        j = m.jacobian(q)
        assert np.allclose(chain.jacobian(d, NAMES, frame="base"), j, atol=1e-5)
        assert np.allclose(dls_pinv(j[:3], 0.02), m.dls_inverse(j[:3], 0.02), atol=1e-12)


def test_jacobians_against_finite_differences_and_screws():
    h = 1e-6
    for q in random_q():
        fr, t = m.frames(q)
        j, ja = m.jacobian(q), None
        if abs(np.cos(rpy_from_matrix(t[:3, :3])[1])) > 0.05:
            ja = m.analytic_jacobian(q)
        for i in range(5):
            a, b = m.frames(q + h * np.eye(5)[i])[1], m.frames(q - h * np.eye(5)[i])[1]
            assert np.allclose((a[:3, 3] - b[:3, 3]) / (2 * h), j[:3, i], atol=1e-8)
            assert np.allclose(log_so3(a[:3, :3] @ b[:3, :3].T) / (2 * h), j[3:, i], atol=1e-7)
            if ja is not None:
                d = rpy_from_matrix(a[:3, :3]) - rpy_from_matrix(b[:3, :3])
                d = (d + np.pi) % (2 * np.pi) - np.pi
                assert np.allclose(d / (2 * h), ja[3:, i], atol=1e-4)
        # space Jacobian column = Ad_T(screw); moving its reference point to the tool gives j
        for i in range(5):
            w = fr[i][:3, :3] @ m.AXES[i]
            v_space = np.cross(fr[i][:3, 3], w)
            assert np.allclose(v_space + np.cross(w, t[:3, 3]), j[:3, i], atol=1e-12)


def test_manipulability_is_sqrt_det():
    for q in random_q():
        j = m.jacobian(q)[:3]
        assert m.manipulability(j) == pytest.approx(np.sqrt(np.linalg.det(j @ j.T)), abs=1e-9)
    assert m.manipulability(m.jacobian(np.zeros(5))[:3]) < 1e-12


def test_position_singularities_of_the_arm():
    """sigma_min equals the distance to the joint1 axis when that is the weakest direction."""
    q = m.best_analytic(np.array([0.02, 0.0, 0.30]))
    assert np.linalg.svd(m.jacobian(q)[:3][:, m.ACTIVE], compute_uv=False)[-1] == pytest.approx(0.02, abs=1e-9)


# ------------------------------------------------------------------ inverse kinematics
def test_analytic_ik_recovers_the_pose():
    found = 0
    for q in random_q(200):
        q[3] = 0.0
        t = m.frames(q)[1]
        phi = q[1] + q[2] + q[4]
        rho = m.L1 * np.sin(q[1]) + m.L2 * np.sin(q[1] + q[2]) + m.L3 * np.sin(phi)
        if rho < 1e-3:                                 # reached backwards: joint1 would turn by pi
            continue
        found += 1
        s = m.ik_analytic(t[:3, 3], phi, 1 if q[2] >= 0 else -1)
        assert np.allclose(m.frames(s)[1], t, atol=1e-9)
        assert np.allclose(np.sin(s - q), 0, atol=1e-7) and np.allclose(np.cos(s - q), 1, atol=1e-7)
    assert found > 80
    assert m.ik_analytic(np.array([0.40, 0, m.H]), np.pi / 2) is None


def test_dls_is_the_minimiser_and_its_gain_is_bounded():
    for q in random_q(30):
        j, v, lam = m.jacobian(q)[:3][:, m.ACTIVE], RNG.normal(size=3), RNG.uniform(0.01, 0.2)
        big = np.vstack([j, lam * np.eye(4)])
        best = np.linalg.lstsq(big, np.append(v, np.zeros(4)), rcond=None)[0]
        assert np.allclose(m.dls_inverse(j, lam) @ v, best, atol=1e-9)
        s = np.linalg.svd(j, compute_uv=False)
        gain = np.linalg.svd(m.dls_inverse(j, lam), compute_uv=False)
        assert np.allclose(np.sort(gain), np.sort(s / (s ** 2 + lam ** 2)), atol=1e-9)
        assert gain.max() <= 1 / (2 * lam) + 1e-12


def test_null_space_motion_does_not_move_the_tool():
    q0 = m.ik_analytic(np.array([0.20, 0, 0.10]), np.radians(152))
    qs, _, e, _ = m.follow(lambda s: np.array([0.20, 0, 0.10]), q0, 3.0, 0.0, 5.0, push_gain=4.0)
    assert m.limit_margin(qs[-1]) > m.limit_margin(q0) + np.radians(5)
    assert e.max() < 1e-5
    j = m.jacobian(m.SEARCH)[:3][:, m.ACTIVE]
    assert np.allclose(j @ (np.eye(4) - np.linalg.pinv(j) @ j), 0, atol=1e-12)


def test_joint_limits_are_never_crossed():
    q0 = m.best_analytic(m.cross_path(0.0))
    for lam in (0.0, 0.05, None):
        qs, qd, _, _ = m.follow(m.cross_path, q0, 2.0, lam, 5.0, qd_max=1.5)
        assert (qs >= m.LOWER).all() and (qs <= m.UPPER).all() and np.abs(qd).max() <= 1.5


def test_slowing_down_keeps_the_path_and_clipping_does_not():
    q0 = m.best_analytic(m.cross_path(0.0))
    _, qd, e, t = m.follow(m.cross_path, q0, 2.0, 0.0, 5.0, qd_max=1.5, stretch=True)
    assert np.abs(qd).max() <= 1.5 and e.max() < 1e-3 and 2.0 < t < 4.0
    assert m.follow(m.cross_path, q0, 2.0, 0.0, 5.0, qd_max=1.5)[2].max() > 0.03


def test_clik_gain_limit():
    """e[k+1] = (1 - K dt) e[k]: stable only for K dt < 2."""
    p = np.array([0.22, 0.0, 0.10])
    q0 = m.best_analytic(p + [0, 0, 1e-4])
    end = {k: m.follow(lambda s: p, q0, 1.0, 0.0, k)[2][-1] for k in (5.0, 90.0, 110.0)}
    assert end[5.0] == pytest.approx(1e-4 * 0.9 ** 50, rel=0.05)
    assert end[90.0] < 1e-8 < 1e-3 < end[110.0]


def test_unreachable_target_needs_damping_that_matches_the_error():
    far = np.array([0.40 * np.sin(0.9), 0.0, m.H + 0.40 * np.cos(0.9)])
    def chatter(method, lam):                         # noqa: E306
        a, b = (m.ik_numeric(far, m.SEARCH, method, lam, max_iter=n)[0] for n in (100, 101))
        return np.abs(a - b).max()
    assert chatter("pinv", 0) > 0.1 and chatter("dls", 0.02) > 0.1
    assert chatter("dls", 0.1) < 1e-6 and chatter("lm", 0) < 1e-6    # 0.1 > |e| / (2 * 0.3 rad)


# ------------------------------------------------------------------ dynamics
def test_closed_form_equals_rnea():
    chain = m.two_r_chain()
    for _ in range(50):
        q, qd, qdd = RNG.uniform(-3, 3, (3, 2))
        mm, c, g = m.planar_2r(q, qd, **m.TWO_R)
        assert np.allclose(mm @ qdd + c @ qd + g, m.rnea(chain, q, qd, qdd), atol=1e-12)
        assert np.allclose(m.mass_matrix(chain, q), mm, atol=1e-12)
        assert np.linalg.eigvalsh(mm).min() > 0
        h = 1e-6
        dm = (m.planar_2r(q + h * qd, qd, **m.TWO_R)[0] - m.planar_2r(q - h * qd, qd, **m.TWO_R)[0]) / (2 * h)
        s = dm - 2 * c
        assert np.allclose(s, -s.T, atol=1e-9)


def test_energy_is_conserved_without_torque():
    p = m.TWO_R

    def acc(q, qd):
        mm, c, g = m.planar_2r(q, qd, **p)
        return np.linalg.solve(mm, -c @ qd - g)

    def energy(q, qd):
        height = p["m1"] * p["c1"] * np.sin(q[0]) + p["m2"] * (p["l1"] * np.sin(q[0]) + p["c2"] * np.sin(q.sum()))
        return 0.5 * qd @ m.planar_2r(q, qd, **p)[0] @ qd + 9.81 * height

    q, qd, dt = np.array([0.3, 0.8]), np.zeros(2), 1e-3
    e0, swing = energy(q, qd), 0.0
    for _ in range(2000):                              # RK4
        k1 = (qd, acc(q, qd))
        k2 = (qd + dt / 2 * k1[1], acc(q + dt / 2 * k1[0], qd + dt / 2 * k1[1]))
        k3 = (qd + dt / 2 * k2[1], acc(q + dt / 2 * k2[0], qd + dt / 2 * k2[1]))
        k4 = (qd + dt * k3[1], acc(q + dt * k3[0], qd + dt * k3[1]))
        q = q + dt / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0])
        qd = qd + dt / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])
        swing = max(swing, 0.5 * qd @ m.planar_2r(q, qd, **p)[0] @ qd)
    assert abs(energy(q, qd) - e0) < 1e-6 * swing


def test_dynamics_against_mujoco():
    mujoco = pytest.importorskip("mujoco")
    for load in (0.0, 0.1):
        body, close = "", ""
        for (o, a, mass, c, inertia) in m.arm_chain(load):
            s = lambda v: " ".join(f"{x:.12g}" for x in v)       # noqa: E731
            full = [inertia[0, 0], inertia[1, 1], inertia[2, 2], inertia[0, 1], inertia[0, 2], inertia[1, 2]]
            body += (f'<body pos="{s(o)}"><joint type="hinge" axis="{s(a)}"/>'
                     f'<inertial pos="{s(c)}" mass="{mass:.12g}" fullinertia="{s(full)}"/>')
            close += "</body>"
        body += f'<site name="tool" pos="{m.TOOL[0]} {m.TOOL[1]} {m.TOOL[2]}"/>'
        model = mujoco.MjModel.from_xml_string(f"<mujoco><worldbody>{body}{close}</worldbody></mujoco>")
        data = mujoco.MjData(model)
        for q in random_q(20):
            qd, qdd = RNG.normal(size=(2, 5))
            data.qpos[:], data.qvel[:], data.qacc[:] = q, qd, qdd
            mujoco.mj_inverse(model, data)
            assert np.allclose(data.qfrc_inverse, m.rnea(m.arm_chain(load), q, qd, qdd), atol=1e-8)
            jp, jr = np.zeros((3, 5)), np.zeros((3, 5))
            mujoco.mj_jacSite(model, data, jp, jr, model.site("tool").id)
            assert np.allclose(np.vstack([jp, jr]), m.jacobian(q), atol=1e-9)


def test_mass_rate_minus_2c_is_skew_and_torque_is_linear_in_the_masses():
    p, h = m.TWO_R, 1e-6
    for _ in range(50):
        q, qd, qdd = RNG.normal(size=(3, 2))
        mass, c, grav = m.planar_2r(q, qd, **p)
        rate = (m.planar_2r(q + h * qd, qd, **p)[0] - m.planar_2r(q - h * qd, qd, **p)[0]) / (2 * h)
        n = rate - 2 * c
        assert np.allclose(n, -n.T, atol=1e-10)
        assert np.allclose(m.regressor_2r(q, qd, qdd) @ m.parameters_2r(**p), mass @ qdd + c @ qd + grav)
    truth = m.parameters_2r(**p)
    est, rank = m.identify_2r()
    assert rank == 5 and np.allclose(est, truth, rtol=0.01)
    est, rank = m.identify_2r(moving=False)            # arm at rest: only the two gravity terms show up
    assert rank == 2 and np.allclose(est[3:], truth[3:], rtol=0.02)


# ------------------------------------------------------------------ mobile bases
def test_general_wheel_equation_covers_every_base():
    r, half = 0.055, 0.1115
    left, right = (m.wheel_row(0, y, 0, 0, r) for y in (half, -half))
    v, w = ch01.forward(3.0, 5.0, r, 2 * half)
    assert left @ [v, 0, w] == pytest.approx(3.0) and right @ [v, 0, w] == pytest.approx(5.0)
    q = np.pi / 4
    rows = [m.wheel_row(x, y, 0, g, 0.05) for x, y, g in
            ((.15, .2, -q), (.15, -.2, q), (-.15, .2, q), (-.15, -.2, -q))]
    a = m.mecanum_inverse(0.05, 0.15, 0.20)
    assert np.allclose(rows, a)
    assert np.allclose(a.T @ a, np.diag([4, 4, 4 * 0.35 ** 2]) / 0.05 ** 2)      # columns are orthogonal
    ring = np.radians([60, 180, 300])
    kiwi = np.array([m.wheel_row(0.15 * np.cos(t), 0.15 * np.sin(t), t + np.pi / 2, 0, 0.05) for t in ring])
    rim = 0.05 * kiwi @ [0.2, -0.1, 0.7]
    t_i = np.stack([-np.sin(ring), np.cos(ring)])
    assert np.allclose(2 / 3 * t_i @ rim, [0.2, -0.1]) and rim.sum() / (3 * 0.15) == pytest.approx(0.7)


def test_parallel_parking_moves_a_differential_drive_sideways():
    for e in (0.2, 0.05):
        t = np.eye(4)
        for s in ([e, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, e], [-e, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, -e]):
            t = t @ m.exp_se3(s)
        assert np.allclose(t[:3, :3], np.eye(3)) and t[1, 3] == pytest.approx(-e * np.sin(e))
        assert abs(t[0, 3]) < e ** 3


CORNERS = [(.15, .2), (-.15, .2), (.15, -.2), (-.15, -.2)]


def test_skid_steer_slip_factor_from_friction():
    for wheelbase, track, ratio in ((0.3, 0.4, 1.0), (0.2, 0.4, 1.0), (0.4, 0.3, 0.7)):
        w = [(sx * wheelbase / 2, sy * track / 2) for sy in (1, -1) for sx in (1, -1)]
        for wl, wr in ((-3, 3), (3, 5), (10, 12)):                      # any path radius
            v = m.skid_steer_equilibrium([wl, wl, wr, wr], w, [20] * 4, 0.055, (0.8, 0.8 * ratio))
            chi = m.slip_factor(wheelbase, track, ratio)
            assert np.allclose(v[[0, 2]], m.skid_steer_twist(wl, wr, 0.055, track, chi), atol=1e-6)
            assert abs(v[1]) < 1e-9
    edge = 1 / np.sqrt(1 + 4 * (0.3 / 0.4) ** 2)                        # front/rear load where the rear sticks
    for ratio, sticks in ((0.97 * edge, True), (1.05 * edge, False)):
        v = m.skid_steer_equilibrium([-3, -3, 3, 3], CORNERS, [ratio, 1, ratio, 1], 0.055, iterations=20000)
        assert (abs(0.055 * 6 / (0.4 * v[2]) - 1) < 1e-3) == sticks


def test_skid_steer_against_mujoco():
    mujoco = pytest.importorskip("mujoco")

    def chi(front):
        wheels = "".join(f'<body pos="{x} {y} 0"><joint name="j{i}" axis="0 1 0" armature="0.5"/>'
                         '<geom type="sphere" size="0.055" mass="0.02"/></body>' for i, (x, y) in enumerate(CORNERS))
        motors = "".join(f'<velocity joint="j{i}" kv="50"/>' for i in range(4))
        model = mujoco.MjModel.from_xml_string(
            '<mujoco><option timestep="0.001" cone="elliptic" impratio="20" integrator="implicitfast"/>'
            '<default><geom condim="3" friction="0.8 0 0" solref="0.04 1" solimp="0.5 0.95 0.002"/></default>'
            '<worldbody><geom type="plane" size="9 9 .1"/><body pos="0 0 0.055"><freejoint/>'
            f'<inertial pos="{0.15 * (2 * front - 1)} 0 0" mass="8" diaginertia=".1 .1 .15"/>{wheels}</body>'
            f'</worldbody><actuator>{motors}</actuator></mujoco>')
        data = mujoco.MjData(model)
        data.ctrl[:] = [-3, -3, 3, 3]
        for _ in range(4000):
            mujoco.mj_step(model, data)
        return 0.055 * 6 / (0.4 * data.qvel[5])
    assert chi(0.5) == pytest.approx(1.5625, rel=0.015)
    v = m.skid_steer_equilibrium([-3, -3, 3, 3], CORNERS, [0.4, 0.6, 0.4, 0.6], 0.055)
    assert chi(0.4) == pytest.approx(0.055 * 6 / (0.4 * v[2]), rel=0.015)


def test_mobile_base_models():
    r, track, wl, wr = 0.055, 0.223, 3.0, 5.0
    v, w = m.skid_steer_twist(wl, wr, r, track, 1.0)
    assert (v, w) == pytest.approx(ch01.forward(wl, wr, r, track))   # chi = 1 is chapter 1
    a = m.mecanum_inverse(0.05, 0.15, 0.20)
    assert np.linalg.matrix_rank(a) == 3
    assert np.allclose(np.array([1, 1, -1, -1]) @ a, 0)                  # wheel rates that only slip
    twist = np.array([0.2, -0.1, 0.5])
    assert np.allclose(np.linalg.pinv(a) @ (a @ twist), twist)
    # the contact point may slide only across the roller axis, which lies at gamma * 45 deg
    for (x, y, gamma), rate in zip(((.15, .2, -1), (.15, -.2, 1), (-.15, .2, 1), (-.15, -.2, -1)), a @ twist):
        contact = np.array([twist[0] - twist[2] * y - 0.05 * rate, twist[1] + twist[2] * x])
        assert abs(contact @ np.array([1.0, gamma])) < 1e-12
    dl, dr = m.ackermann_angles(0.8, 0.30, 0.20)
    assert 1 / np.tan(dr) - 1 / np.tan(dl) == pytest.approx(0.20 / 0.30)
