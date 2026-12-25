"""Tests for ch02_wheel_pid.py.  Run:  python3 -m pytest -q docs/scripts

The last test compiles the original PID and feedforward of repo A and compares them with the book
code. It is skipped when `_references/` or g++ is missing.
"""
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
import ch02_wheel_pid as c2  # noqa: E402

CORE = (Path(__file__).resolve().parents[2]
        / "_references/esp32-4wd-amr-ros2-humble/firmware_esp32/lib/amr_core/src")
R = 0.2 / 0.055                     # wheel speed at 0.2 m/s [rad/s]


def test_identification_recovers_the_motor():
    true = dict(gain=18.0, u0=0.28, tau=0.11)
    duty = (0.5, 0.7, 0.9)
    fits = [c2.fit_step(*c2.duty_step(u, **true), t_settled=0.7) for u in duty]
    gain, u0 = c2.fit_static(duty, [w for w, _ in fits])
    assert gain == pytest.approx(true["gain"], rel=0.01)
    assert u0 == pytest.approx(true["u0"], abs=0.005)
    assert np.mean([tau for _, tau in fits]) == pytest.approx(true["tau"], abs=0.004)


@pytest.mark.parametrize("w", [1.0, R, 8.0])
def test_count_speed_noise_matches_formula(w):
    def rms(make):
        errs = [c2.measure_speed(make(), lambda t: np.full_like(t, w), 3.0, s) for s in range(12)]
        return math.sqrt(np.mean(np.square(errs)))

    q = c2.Q_EDGE / c2.T
    f = w / q % 1
    assert rms(lambda: c2.CountSpeed(1.0)) == pytest.approx(q * math.sqrt(f * (1 - f)), rel=0.05)
    assert rms(c2.CountSpeed) == pytest.approx(q / 6, rel=0.15)
    assert rms(c2.EdgeTimeSpeed) < 0.002


def test_speed_estimator_delays():
    def delay(est):
        return -np.mean(c2.measure_speed(est, lambda t: 14.0 * t, 2.0)) / 14.0

    a = 0.25
    assert delay(c2.CountSpeed(a)) == pytest.approx(c2.T / 2 + c2.T * (1 - a) / a, abs=1.5e-3)
    assert delay(c2.EdgeTimeSpeed()) == pytest.approx(c2.T / 2, abs=1.5e-3)


def test_edge_time_speed_decays_when_the_wheel_stops():
    est = c2.EdgeTimeSpeed()
    est.update(10, 0.010, 0.010)
    assert est.update(10, 0.010, 0.510) == pytest.approx(c2.Q_EDGE / 0.5)
    assert est.update(9, 0.600, 0.610) < 0


def test_loop_poles_match_a_direct_linear_simulation():
    kp, ki, al, dt = c2.KP, c2.KI, c2.ALPHA, c2.T
    a, n = math.exp(-dt / c2.TAU / 1000), 1000
    w, y, integral, ys = 1.0, 0.0, 0.0, []
    for _ in range(80):
        v, travel = integral - kp * y, 0.0
        for _ in range(n):
            new = a * w + c2.K * (1 - a) * v
            travel += (w + new) / 2 * dt / n
            w = new
        y += al * (travel / dt - y)
        integral -= ki * dt * y
        ys.append(y)
    # Cayley-Hamilton: the output obeys the characteristic polynomial of the pole set.
    c = np.real(np.poly(c2.loop_poles()))
    ys = np.array(ys)
    residual = ys[3:] * c[0] + ys[2:-1] * c[1] + ys[1:-2] * c[2] + ys[:-3] * c[3]
    assert np.abs(residual).max() < 1e-6 * np.abs(ys).max()


def test_pole_placement_and_stability_margin():
    kp, ki = c2.gains(c2.K, c2.TAU, 12.0, 0.8)
    roots = np.roots([c2.TAU, 1 + c2.K * kp, c2.K * ki])
    assert np.abs(roots) == pytest.approx(12.0)
    assert -roots.real / np.abs(roots) == pytest.approx(0.8)
    factor = c2.critical("ki")
    assert np.abs(c2.loop_poles(ki=0.99 * factor * c2.KI)).max() < 1
    assert np.abs(c2.loop_poles(ki=1.01 * factor * c2.KI)).max() > 1


def test_no_derivative_kick_and_no_bias_when_gains_change():
    pid = c2.Pid(0.0, 0.0, 1.0)
    pid.update(0.0, 1.0, 0.01, lo=-99, hi=99)
    assert pid.update(50.0, 1.0, 0.01, lo=-99, hi=99) == 0.0
    pid = c2.Pid(0.1, 0.6)
    for _ in range(50):
        pid.update(2.0, 1.0, 0.02)
    before = pid.update(1.0, 1.0, 0.02)
    pid.ki = 1.2
    assert pid.update(1.0, 1.0, 0.02) == before


def test_integral_never_pushes_past_the_real_limit():
    rng = random.Random(5)
    pid = c2.Pid(0.05, 2.0)
    for _ in range(20000):
        target, meas, ff = rng.uniform(-9, 9), rng.uniform(-9, 9), rng.uniform(-1, 1)
        old = pid.i
        out = pid.update(target, meas, 0.02, ff)
        base = ff + pid.kp * (target - meas)
        assert -1.0 <= out <= 1.0 and abs(pid.i) <= pid.i_max
        if pid.i > old:
            assert base + pid.i <= 1.0 + 1e-12
        if pid.i < old:
            assert base + pid.i >= -1.0 - 1e-12


def test_windup_release_time():
    def release(update):
        """Stuck wheel for 2 s, then 20 % overspeed: periods until the duty leaves saturation."""
        for _ in range(100):
            update(0.0)
        n = 1
        while update(1.2 * R) >= 1.0:
            n += 1
        return n

    repo, pid = c2.RepoA(), c2.Pid()
    n_repo = release(lambda y: repo.update(R, y, c2.T))
    e = 0.2 * R
    t_x = (c2.I_MAX - (1 - c2.feedforward(R) + c2.KP * e)) / (c2.KI * e)
    assert n_repo == math.ceil(t_x / c2.T)
    assert release(lambda y: pid.update(R, y, c2.T, c2.feedforward(R))) == 1


def test_exact_feedforward_forces_overshoot_unless_the_error_uses_the_expected_response():
    t, w, _, i = c2.simulate(c2.RepoA(), lambda t: R, 3)
    assert abs(i[-1]) < 0.01                    # the integral of the error returns to zero
    assert w.max() > 1.3 * R
    for motor in ({}, {"gain": 0.8 * c2.K}, {"gain": 1.3 * c2.K}, {"u0": 0.25}, {"u0": 0.42},
                  {"tau": 0.05}, {"tau": 0.12}):
        w = c2.simulate(c2.Book(), lambda t: R, 3, c2.Wheel(**motor))[1]
        assert w.max() < 1.06 * R
        assert w[-50:].mean() == pytest.approx(R, rel=0.02)


def test_book_controller_works_in_reverse():
    ctrl = c2.Book()
    fwd = [ctrl.update(R, 0.3 * k, c2.T) for k in range(10)]
    ctrl = c2.Book()
    assert [ctrl.update(-R, -0.3 * k, c2.T) for k in range(10)] == pytest.approx([-u for u in fwd])


@pytest.mark.skipif(not CORE.exists() or shutil.which("g++") is None, reason="needs _references/ and g++")
def test_matches_repo_a_cpp(tmp_path):
    (tmp_path / "wrap.cpp").write_text("""
#include "amr_open_loop.h"
#include "amr_pid.h"
extern "C" void run(const float* g, const float* in, int n, float* pid_out, float* total) {
  amr::PidController pid({g[0], g[1], g[2]}, {1.0f, g[3]}, g[4]);
  amr::OpenLoopModel m;
  m.full_speed = g[5]; m.min_duty = g[6]; m.max_duty = 1.0f; m.stop_speed = 0.1f;
  for (int i = 0; i < n; ++i) {
    pid_out[i] = pid.update(in[3 * i], in[3 * i + 1], in[3 * i + 2]);
    total[i] = amr::feedforwardPlusPid(in[3 * i], pid_out[i], m);
  }
}
""", encoding="utf-8")
    lib_path = tmp_path / "libpid.so"
    subprocess.run(["g++", "-std=c++17", "-O1", "-shared", "-fPIC", f"-I{CORE}", str(tmp_path / "wrap.cpp"),
                    str(CORE / "amr_pid.cpp"), "-o", str(lib_path)], check=True)
    lib = ctypes.CDLL(str(lib_path))

    rng, n = np.random.default_rng(4), 4000
    data = np.column_stack([rng.uniform(-12, 12, n), rng.uniform(-12, 12, n), rng.uniform(0.01, 0.03, n)])
    data[:, 0] = np.repeat(data[::40, 0], 40)              # hold each target for 40 periods
    data = data.astype(np.float32)
    kd = 0.002
    g = np.array([c2.KP, c2.KI, kd, c2.I_MAX, 0.02, c2.W_FULL, c2.U_MIN], dtype=np.float32)
    pid_out, total = np.zeros(n, np.float32), np.zeros(n, np.float32)
    ptr = [x.ctypes.data_as(ctypes.c_void_p) for x in (g, data, pid_out, total)]
    lib.run(ptr[0], ptr[1], ctypes.c_int(n), ptr[2], ptr[3])

    pid, repo = c2.Pid(kd=kd), c2.RepoA()
    repo.pid = c2.Pid(kd=kd)
    assert [pid.update(*map(float, row)) for row in data] == pytest.approx(list(pid_out), abs=2e-5)
    assert [repo.update(*map(float, row)) for row in data] == pytest.approx(list(total), abs=2e-5)
