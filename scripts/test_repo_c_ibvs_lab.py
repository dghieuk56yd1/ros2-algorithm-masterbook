"""Tests for repo_c_ibvs_lab.py. Most need _references/, xacro and pyyaml; one also needs g++."""
import math
import shutil
import subprocess

import numpy as np
import pytest

import repo_c_ibvs_lab as c


@pytest.fixture(scope="module")
def robot():
    if not c.REPO.exists():
        pytest.skip("needs _references/esp32-eye-in-hand-arm-ros2-humble")
    pytest.importorskip("xacro")
    pytest.importorskip("yaml")
    return c.matched_robot(c.settings())


def test_servo_ratio_formula_against_the_filter():
    for lag in range(5):
        flt, y = c.Butterworth([0.0]), [np.zeros(1)] * (lag + 1)
        for _ in range(400):
            y.append(flt.step(y[-1 - lag] + 0.01).copy())
        assert (y[-1] - y[-101])[0] / 100 / 0.01 == pytest.approx(c.servo_ratio(lag), rel=1e-6)


def test_ratio_with_the_real_rates():
    assert 1 / c.speed_ratio() == pytest.approx(2.97, abs=0.05)
    assert 1 / c.speed_ratio(0.03) == pytest.approx(3.80, abs=0.05)


def test_pwm_truncates_downwards():
    deg = np.linspace(20, 160, 5000)
    for bits in (10, 16):
        err = deg - c.through_pwm(deg, bits)
        assert err.min() >= -1e-9 and err.max() <= c.pwm_step(bits) + 0.09 + 1e-9
    assert c.pwm_step(10) == pytest.approx(1.758, abs=1e-3)


def test_smooth_step_equals_motion_h(tmp_path):
    header = c.REPO / "firmware/esp32_arm_controller/include/motion.h"
    if not (header.exists() and shutil.which("g++")):
        pytest.skip("needs _references/ and g++")
    src = tmp_path / "t.cpp"
    src.write_text(f'#include <cstdio>\n#include "{header}"\n' + """
int main() {
  float pos = 0, vel = 0;
  for (int i = 0; i < 400; ++i) {
    smooth_step(i < 150 ? 40.f : -10.f, 60.f, 240.f, 0.01f, pos, vel);
    printf("%.6f %.6f\\n", pos, vel);
  }
}""")
    subprocess.run(["g++", "-std=c++17", str(src), "-o", str(tmp_path / "t")], check=True)
    out = np.array([list(map(float, r.split())) for r in
                    subprocess.run([str(tmp_path / "t")], capture_output=True, text=True).stdout.splitlines()])
    pos = vel = 0.0
    for i, (p, v) in enumerate(out):
        pos, vel = c.smooth_step(40.0 if i < 150 else -10.0, 60.0, 240.0, 0.01, pos, vel)
        assert pos == pytest.approx(p, abs=2e-2) and vel == pytest.approx(v, abs=0.2)


def test_taught_pixel_contradicts_the_urdf(robot):
    expected, seen = c.taught_point(c.settings())
    assert (expected - seen)[:2] * 1e3 == pytest.approx([-20.1, 22.6], abs=0.1)
    plain, q = c.Robot(), dict(zip(c.ARM, c.settings()["search_pose"]))
    tool = plain.tool.fk(q)
    p = tool[:3, 3] + tool[:3, 2] * c.settings()["reach_distance"]
    cam = plain.cam.fk(q)
    assert cam[:3, :3].T @ (p - cam[:3, 3]) == pytest.approx(expected, abs=1e-6)


def test_plane_depth_inverts_the_camera(robot):
    q = np.array(c.settings()["search_pose"])
    uv, z = c.Robot().pixel(q, (0.24, 0.03, 0.02))
    cam = c.Robot().cam.fk(dict(zip(c.ARM, q)))
    assert c.plane_depth(cam, uv, c.F_TRUE, 0.02) == pytest.approx(z, abs=1e-9)


def test_pick_ends_over_the_object(robot):
    r = c.pick(robot, c.settings(), (0.23, 0.0, 0.02), bits=16, noise_px=0.0)
    assert r["ok"] and np.abs(r["error"][:2]).max() < 4e-3
    assert r["tool"][2, 3] == pytest.approx(0.020, abs=2e-3)


def test_near_object_never_ends(robot):
    r = c.pick(robot, c.settings(), (0.17, 0.0, 0.02), bits=16, noise_px=0.0, seconds=15)
    assert not r["ok"] and robot.limits["joint5"][1] - r["q"][4] < 0.09


def test_delay_compensation_removes_the_overshoot(robot):
    over = []
    for comp in (False, True):
        r = c.pick(robot, c.settings(), (0.245, 0.05, 0.02), bits=16, noise_px=0.0, jog_scale=14, compensate=comp, reach=False)
        ex = r["trace"][:, 1]
        over.append((-ex * np.sign(ex[0])).max() / abs(ex[0]))
    assert over[0] > 0.2 and over[1] < 0.1


def test_handeye_recovers_the_camera(robot):
    exact = c.calibrate(robot, bits=24, sigma=(0.0, 0.0))
    assert exact[0] < 0.2 and exact[1] < 1.0
    coarse = np.median([c.calibrate(robot, bits=10, seed=k) for k in range(8)], axis=0)
    fine = np.median([c.calibrate(robot, bits=16, seed=k) for k in range(8)], axis=0)
    assert coarse[0] > 2 * fine[0]
    assert fine[1] < 5 and math.isfinite(coarse[1])
