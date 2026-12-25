"""Tests for mecanum_lab.py. Requires numpy, pytest; the MuJoCo tests are skipped without `mujoco`."""
import importlib.util
import math
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parent))
import mecanum_lab as m  # noqa: E402
from manipulator_dls_ik import wheel_row  # noqa: E402

RNG = np.random.default_rng(0)
needs_mujoco = pytest.mark.skipif(importlib.util.find_spec("mujoco") is None, reason="mujoco not installed")


def test_jacobian_matches_the_wheel_equation_of_chapter_02():
    for row, (x, y), g in zip(m.J, m.POS, (-1, 1, 1, -1)):
        assert np.allclose(row, wheel_row(x, y, 0.0, g * math.pi / 4, m.R))


def test_pseudo_inverse_and_null_vector():
    assert np.allclose(m.J_PLUS, np.linalg.pinv(m.J))
    assert np.allclose(m.J_PLUS @ m.J, np.eye(3))
    assert np.allclose(m.NULL @ m.J, 0) and math.isclose(np.linalg.norm(m.NULL), 1)
    assert np.allclose(np.eye(4) - m.J @ m.J_PLUS, np.outer(m.NULL, m.NULL))


@pytest.mark.parametrize("bad", range(4))
def test_three_wheels_recover_any_twist(bad):
    for t in RNG.uniform(-1, 1, (20, 3)):
        w = m.J @ t
        w[bad] += RNG.uniform(-5, 5)
        assert np.allclose(m.recover_twist_3wheel(w, bad), t)
        keep = [i for i in range(4) if i != bad]
        assert np.allclose(np.linalg.solve(m.J[keep], w[keep]), t)


def test_three_wheels_double_the_variance():
    keep = [0, 1, 3]
    four, three = np.linalg.inv(m.J.T @ m.J), np.linalg.inv(m.J[keep].T @ m.J[keep])
    assert np.allclose(np.diag(three), 2 * np.diag(four))


def test_blind_spot_every_symmetric_slip_is_invisible():
    for t in RNG.uniform(-1, 1, (20, 3)):
        assert abs(m.null_residual(m.J @ t)) < 1e-9


def test_scaling_keeps_direction_and_curvature_and_is_the_largest_possible():
    for t in RNG.uniform(-1, 1, (200, 3)):
        s = m.scale_twist(t)
        assert np.allclose(np.cross(s, t), 0, atol=1e-12)
        peak = np.abs(m.J @ t).max()
        assert math.isclose(peak * m.R, abs(t[0]) + abs(t[1]) + m.K * abs(t[2]))          # the octahedron
        assert math.isclose(np.abs(m.J @ s).max(), min(peak, m.W_MAX))
        y = m.scale_keep_yaw(t)
        assert np.abs(m.J @ y).max() <= m.W_MAX + 1e-9 and abs(y[0] * t[1] - y[1] * t[0]) < 1e-12


def test_naive_clamp_bends_the_path():
    raw = m.clamp_wheels((0.3, 0.2, 1.0))
    t = m.J_PLUS @ raw
    assert abs(m.null_residual(raw)) > 2 and abs(math.degrees(math.atan2(t[1], t[0]) - math.atan2(0.2, 0.3))) > 2.5


def test_friction_puts_all_slip_on_the_lightest_wheel():
    for light in range(4):
        loads = np.full(4, 10.0)
        loads[light] = 6.0
        w = m.J @ (0.25, 0.05, 0.3)
        w[2] -= 3.0
        t = m.friction_twist(w, loads)
        slip = np.abs(m.J @ t - w)
        assert int(np.argmax(slip)) == light and np.sort(slip)[2] < 1e-3
        assert math.isclose(slip.max(), 2 * abs(m.null_residual(w)), rel_tol=1e-3)


def test_diagnose_separates_a_wrong_count_from_fighting_wheels():
    t = np.array([0.2, 0.1, 0.4])
    for bad in range(4):
        w = m.J @ t
        w[bad] += 2.0
        verdict, pair = m.diagnose(w, t[2])
        assert verdict == "one wheel is wrong" and bad in pair
        assert np.allclose(m.robust_twist(w, t[2], t[:2]), t)
    w = m.J @ t + 2.0 * m.NULL                              # the body really follows least squares
    assert m.diagnose(w, t[2])[0] == "wheels fight, least squares holds"
    assert np.allclose(m.robust_twist(w, t[2], t[:2]), t)
    assert m.diagnose(m.J @ t, t[2] + 0.3)[0] == "body turns differently"
    assert m.diagnose(m.J @ t, t[2])[0] == "consistent"


def test_plant_drives_the_commanded_twist():
    for t in ((0.3, 0, 0), (0, 0.3, 0), (0, 0, 1.0)):
        d = m.drive(m.hold(t, 2.0))
        assert np.allclose(d["twist"][-20:].mean(0), t, atol=0.012)


def test_strafe_turns_when_the_load_is_off_centre_and_forward_does_not():
    yaw = [m.drive(m.hold(t, 3.0), cx=0.02)["twist"][-20:, 2].mean() for t in ((0.3, 0, 0), (0, 0.3, 0))]
    assert abs(yaw[0]) < 1e-3 and yaw[1] > 5e-3


def test_null_residual_misses_a_held_body_but_sees_a_jam():
    held = m.drive(m.hold((0.25, 0, 0), 4.0), events=[(2.0, 4.0, dict(snag=True))], cx=0.01)
    jam = m.drive(m.hold((0.25, 0, 0), 4.0), events=[(2.0, 4.0, dict(jam={2: 0.95}))], cx=0.01)
    assert abs(held["null"][150:].mean()) < 0.05 and held["twist"][150:, 0].mean() < 0.15
    assert jam["null"][150:].mean() > 0.8


def test_plant_does_not_depend_on_its_time_step():
    ends = [m.drive(m.wander(3, 6.0), 3, cx=0.01, rough=1.5, dt=0.02)["truth"][-1]]
    p = m.MecanumPlant.__init__.__defaults__
    try:
        m.MecanumPlant.__init__.__defaults__ = tuple(0.0005 if v == 0.002 else v for v in p)
        ends.append(m.drive(m.wander(3, 6.0), 3, cx=0.01, rough=1.5, dt=0.02)["truth"][-1])
    finally:
        m.MecanumPlant.__init__.__defaults__ = p
    assert np.allclose(ends[0], ends[1], atol=0.004)


def test_ekf_isolates_a_dead_encoder():
    d = m.drive(m.hold((0.25, 0.0, 0.3), 6.0), 1, [(3.0, 5.0, dict(ticks=(1, 0.0), open_loop=True))], cx=0.01)
    f, bad = m.MecanumEkf(0.0, m.ANISO, m.ETA, "isolate"), []
    for w, g, a in zip(d["enc"], d["gyro"], d["acc"]):
        f.predict(g, a, d["dt"])
        f.wheels(w, d["dt"])
        bad.append(f.bad)
    during = bad[155:245]
    assert during.count(1) > 0.9 * len(during)
    assert sum(b is not None for b in bad[:145]) <= 3
    assert np.hypot(*(f.x[:2] - d["truth"][-1, :2])) < 0.05


def test_time_table_respects_the_wheel_limit():
    path = m.holonomic_path()
    t = m.time_table(path, 0.45)
    d = np.diff(path, axis=0) / np.diff(t)[:, None]
    th = (path[1:, 2] + path[:-1, 2]) / 2
    body = np.column_stack([np.cos(th) * d[:, 0] + np.sin(th) * d[:, 1], -np.sin(th) * d[:, 0] + np.cos(th) * d[:, 1], d[:, 2]])
    assert np.abs(body @ m.J.T).max() <= 0.95 * m.W_MAX + 1e-6


def test_mpc_never_asks_for_contradicting_wheels():
    r = m._track((3, 0.45, 0))
    assert r[0] < 0.006 and r[4] < 1e-6


@pytest.mark.skipif(shutil.which("g++") is None, reason="g++ not installed")
def test_firmware_header_matches_the_python_version(tmp_path):
    (tmp_path / "t.cpp").write_text("""
#include "mecanum_kinematics.h"
#include <cstdio>
int main() {
  amr::MecanumGeometry g{0.05f, 0.2115f}; amr::Twist2D t; int bad;
  while (std::scanf("%f %f %f %d", &t.vx, &t.vy, &t.wz, &bad) == 4) {
    float w[4]; amr::mecanumInverse(g, t, 10.0f, w); auto f = amr::mecanumForward(g, w);
    std::printf("%f %f %f %f %f %f %f ", w[0], w[1], w[2], w[3], f.vx, f.vy, f.wz);
    w[bad] += 3; std::printf("%f ", amr::mecanumNull(w)); amr::mecanumRebuild(w, bad); std::printf("%f\\n", w[bad]);
  }
}""")
    exe = tmp_path / "t"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Werror", f"-I{Path(__file__).parent}", str(tmp_path / "t.cpp"), "-o", str(exe)], check=True)
    cases = [(*RNG.uniform(-0.6, 0.6, 2), RNG.uniform(-2, 2), i % 4) for i in range(40)]
    out = subprocess.run([str(exe)], input="\n".join(" ".join(map(str, c)) for c in cases), capture_output=True, text=True, check=True).stdout
    for c, row in zip(cases, np.loadtxt(out.splitlines())):
        s = m.scale_twist(c[:3])
        assert np.allclose(row[:4], m.J @ s, atol=1e-4) and np.allclose(row[4:7], s, atol=1e-5)
        assert math.isclose(row[7], 3 * m.NULL[c[3]], abs_tol=1e-4) and math.isclose(row[8], row[c[3]], abs_tol=1e-4)


@needs_mujoco
def test_mujoco_models_follow_the_four_motions():
    for t in m.MJ_TESTS.values():
        for kind, tol in (("skate", 8.0), ("force", 2.0)):
            assert m.mujoco_motion(kind, t, seconds=1.0)[0] < tol
    r = m.mujoco_motion("rollers", (0.0, 0.3, 0.0), seconds=1.0)
    assert 0.94 < r[2] < 0.99


@needs_mujoco
def test_mujoco_lifted_corner_breaks_strafe_while_the_null_residual_stays_small():
    import mujoco_contact_lab as mj

    t, w = m.mujoco_twist(mj.mecanum_speeds(0, 0.3, 0), lift=2)
    assert abs(math.degrees(math.atan2(t[1], t[0])) - 90) > 15 and abs(m.null_residual(w)) < 0.4


@needs_mujoco
def test_mujoco_roller_loss_turns_an_unbalanced_strafe():
    import mujoco_contact_lab as mj

    t, _ = m.mujoco_twist(mj.mecanum_speeds(0, 0.3, 0), (0.04, 0.0), loss=True)
    assert t[1] < 0.29 and math.degrees(t[2] / t[1]) > 1.0
