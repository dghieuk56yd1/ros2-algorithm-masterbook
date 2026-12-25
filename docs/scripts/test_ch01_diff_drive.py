"""Tests for ch01_diff_drive.py.  Run:  python3 -m pytest -q docs/scripts

The last test compiles the original C++ of repo A and compares it with the book code. It is skipped
when `_references/` or g++ is missing.
"""
import cmath
import ctypes
import math
import random
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parent))
import ch01_diff_drive as c1  # noqa: E402

CORE = (Path(__file__).resolve().parents[2]
        / "_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src")


def test_forward_inverts_inverse():
    for v in (-0.4, 0.0, 0.3):
        for w in (-3.0, 0.0, 1.7):
            assert c1.forward(*c1.inverse(v, w)) == pytest.approx((v, w), abs=1e-12)


def test_limit_keeps_curvature_and_reaches_the_limit():
    wl, wr = c1.limit_wheels(*c1.inverse(0.4, 3.0), 10.0)
    v, w = c1.forward(wl, wr)
    assert max(abs(wl), abs(wr)) == pytest.approx(10.0)
    assert w / v == pytest.approx(3.0 / 0.4)
    assert c1.limit_wheels(1.0, -2.0, 10.0) == (1.0, -2.0)
    assert c1.limit_wheels(0.0, 0.0, 10.0) == (0.0, 0.0)


def test_wrap_and_tick_overflow():
    assert c1.wrap(-math.pi) == pytest.approx(math.pi)
    assert c1.wrap(2 * math.pi + 0.25) == pytest.approx(0.25)
    assert c1.tick_delta(-2**31 + 3, 2**31 - 2) == 5
    assert c1.tick_delta(2**31 - 2, -2**31 + 3) == -5


def test_exact_arc_does_not_depend_on_step_count():
    one = c1.run(c1.odom_step, (0.2, -0.1, 0.3), 0.30, 0.45, 1)
    many = c1.run(c1.odom_step, (0.2, -0.1, 0.3), 0.30 / 1000, 0.45 / 1000, 1000)
    assert many == pytest.approx(one, abs=1e-12)


def test_euler_and_midpoint_error_closed_form():
    """Section 1.3: midpoint = exact / sinc(dth/2); Euler = midpoint rotated by -dth/2."""
    dl, dr, n = 0.004, 0.010, 40
    half = (dr - dl) / c1.L / 2
    exact, mid, euler = (complex(*c1.run(f, (0.0, 0.0, 0.0), dl, dr, n)[:2])
                         for f in (c1.odom_step, c1.midpoint_step, c1.euler_step))
    assert mid == pytest.approx(exact / c1.sinc(half), abs=1e-12)
    assert euler == pytest.approx(mid * cmath.exp(-1j * half), abs=1e-12)


def test_covariance_jacobians_match_finite_differences():
    th, dl, dr, h = 0.7, 0.02, 0.05, 1e-6

    def f(q):
        return np.array(c1.odom_step((q[0], q[1], q[2]), q[3], q[4]))

    q0 = np.array([0.3, -0.2, th, dl, dr])
    J = np.column_stack([(f(q0 + h * e) - f(q0 - h * e)) / (2 * h) for e in np.eye(5)])
    P0, k = np.diag([1e-4, 2e-4, 3e-4]), 1e-4
    want = J[:, :3] @ P0 @ J[:, :3].T + J[:, 3:] @ np.diag([k * dl, k * dr]) @ J[:, 3:].T
    # cov_step uses the midpoint Jacobian, so it differs from the exact one by O(dth^2) ~ 2 %.
    scale = np.sqrt(np.outer(np.diag(want), np.diag(want)))
    assert np.abs((c1.cov_step(P0, th, dl, dr, k) - want) / scale).max() < ((dr - dl) / c1.L) ** 2


@pytest.mark.parametrize("dl, dr", [(0.004, 0.004), (0.003, 0.005), (-0.002, 0.002)])
def test_covariance_matches_monte_carlo(dl, dr):
    n, k = 300, 1e-5
    P, M = c1.propagate(dl, dr, n, k), c1.monte_carlo(dl, dr, n, k)
    scale = np.sqrt(np.outer(np.diag(P), np.diag(P)))
    assert np.abs((P - M) / scale).max() < 0.05


def test_covariance_straight_line_closed_form():
    k, d, n = 1e-5, 2.0, 2000
    P = c1.propagate(d / n, d / n, n, k)
    q = 2 * k / c1.L**2
    assert P[2, 2] == pytest.approx(q * d, rel=1e-6)
    assert P[0, 0] == pytest.approx(k * d / 2, rel=1e-6)
    assert P[1, 1] == pytest.approx(q * d**3 / 3, rel=1e-3)
    assert P[1, 2] == pytest.approx(q * d**2 / 2, rel=1e-3)


def test_calibration_recovers_true_parameters():
    r_fw, l_fw, r_true, l_true = 0.055, 0.223, 0.0535, 0.231
    phi = 2.0 / r_true                                  # wheel angle for a true 2 m straight run
    r_new = c1.calibrate_radius(r_fw, phi * r_fw, 2.0)
    assert r_new == pytest.approx(r_true)
    yaw_true = 10 * math.pi
    phi = yaw_true * l_true / (2 * r_true)              # wheel angle for five true turns
    assert c1.calibrate_separation(l_fw, 2 * r_new * phi / l_fw, yaw_true) == pytest.approx(l_true)
    old = c1.calibrate_separation(l_fw, 2 * r_fw * phi / l_fw, yaw_true, r_new / r_fw)
    assert old == pytest.approx(l_true)


def test_radius_ratio_from_sideways_drift():
    rl, rr, phi = 0.0548, 0.0552, 55.0
    x, y, _ = c1.odom_step((0.0, 0.0, 0.0), rl * phi, rr * phi)
    assert c1.radius_ratio(x, y) == pytest.approx(rr / rl, rel=1e-9)


@pytest.mark.skipif(not CORE.exists() or shutil.which("g++") is None, reason="needs _references/ and g++")
def test_matches_repo_a_cpp(tmp_path):
    (tmp_path / "wrap.cpp").write_text("""
#include "amr_diff_drive.h"
extern "C" void odom(double* p, const double* d, int n, double l) {
  amr::Odometry2D o; o.reset(p[0], p[1], p[2]);
  for (int i = 0; i < n; ++i) o.update(d[2 * i], d[2 * i + 1], l);
  p[0] = o.x(); p[1] = o.y(); p[2] = o.yaw();
}
extern "C" void wheels(float v, float w, float r, float l, float m, float* out) {
  const amr::WheelPair q = amr::limitWheelSpeeds(amr::DiffDriveKinematics(r, l).toWheelSpeeds(v, w), m);
  out[0] = q.left; out[1] = q.right;
}
""", encoding="utf-8")
    lib_path = tmp_path / "liba.so"
    subprocess.run(["g++", "-std=c++17", "-O1", "-shared", "-fPIC", f"-I{CORE}", str(tmp_path / "wrap.cpp"),
                    str(CORE / "amr_diff_drive.cpp"), "-o", str(lib_path)], check=True)
    lib = ctypes.CDLL(str(lib_path))
    lib.odom.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_int, ctypes.c_double]
    lib.wheels.argtypes = [ctypes.c_float] * 5 + [ctypes.c_void_p]

    rng = random.Random(3)
    steps = [(rng.uniform(-0.01, 0.02), rng.uniform(-0.01, 0.02)) for _ in range(5000)]
    pose = (0.1, -0.2, 0.4)
    buf = (ctypes.c_double * 3)(*pose)
    flat = (ctypes.c_double * 10000)(*[d for s in steps for d in s])
    lib.odom(buf, flat, len(steps), c1.L)
    for s in steps:
        pose = c1.odom_step(pose, *s)
    assert list(buf) == pytest.approx(pose, abs=1e-9)

    out = (ctypes.c_float * 2)()
    for v, w, limit in ((0.2, 0.5, 15.0), (0.4, 3.0, 10.0), (-0.4, 2.0, 5.0)):
        lib.wheels(v, w, c1.R, c1.L, limit, out)
        assert list(out) == pytest.approx(c1.limit_wheels(*c1.inverse(v, w), limit), rel=1e-5)
