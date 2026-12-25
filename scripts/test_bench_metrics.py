"""Tests for bench_metrics.py (numpy only)."""
import math

import numpy as np
import pytest

import bench_metrics as b


def circle(n=400, r=1.0):
    a = np.linspace(0, 2 * np.pi, n)
    return np.column_stack([r * np.sin(a), r * (1 - np.cos(a)), a])


def test_ate_of_a_shift_vanishes_after_alignment():
    ref = circle()
    c, s = math.cos(0.3), math.sin(0.3)
    est = ref.copy()
    est[:, :2] = ref[:, :2] @ np.array([[c, s], [-s, c]]) + [0.5, -0.2]
    assert b.ate(ref, ref) == 0
    assert b.ate(ref, est) > 0.4
    assert b.ate(ref, est, aligned=True) < 1e-12


def test_alignment_never_mirrors():
    ref = circle()
    est = ref * [1, -1, 1]
    rot, _ = b.align(ref, est)
    assert np.linalg.det(rot) == pytest.approx(1)


def test_rpe_sees_the_scale_error_of_one_metre():
    x = np.linspace(0, 10, 1001)
    ref = np.column_stack([x, 0 * x, 0 * x])
    est = ref * [1.02, 1, 1]
    p, a = b.rpe(ref, est)
    assert p == pytest.approx(0.02, rel=0.02) and a == 0


def test_sync_interpolates_and_handles_the_wrap_of_yaw():
    t = np.array([0.0, 1.0])
    ref = np.array([[0, 0, math.radians(179)], [1, 0, math.radians(-179)]])
    _, r, _ = b.sync(t, ref, np.array([0.5]), np.zeros((1, 3)))
    assert r[0, 0] == 0.5 and abs(b.wrap(r[0, 2] - math.pi)) < 1e-9


def test_step_metrics_of_a_second_order_system():
    zeta, wn = 0.5, 4.0
    t = np.arange(0, 6, 1e-3)
    wd = wn * math.sqrt(1 - zeta ** 2)
    y = 1 - np.exp(-zeta * wn * t) * (np.cos(wd * t) + zeta * wn / wd * np.sin(wd * t))
    m = b.step_metrics(t, 0.2 * y, 0.2)
    assert m["overshoot"] == pytest.approx(math.exp(-math.pi * zeta / math.sqrt(1 - zeta ** 2)), abs=1e-3)
    assert 1.0 < m["settle"] < 1.6 and abs(m["steady_error"]) < 1e-3


def test_jitter_counts_steps_back():
    j = b.jitter([0, 0.02, 0.06, 0.05, 0.08])
    assert j["backwards"] == 1 and j["hz"] == pytest.approx(50)


def test_wilson_interval():
    lo, hi = b.success_interval(9, 10)
    assert lo == pytest.approx(0.596, abs=2e-3) and hi == pytest.approx(0.982, abs=2e-3)


def test_command_line(tmp_path, capsys):
    ref = circle()
    t = np.arange(len(ref)) * 0.02
    z = np.zeros(len(ref))
    np.savetxt(tmp_path / "a.tum", np.column_stack([t, ref[:, 0], ref[:, 1], z, z, z, np.sin(ref[:, 2] / 2), np.cos(ref[:, 2] / 2)]))
    b.main(["ate", str(tmp_path / "a.tum"), str(tmp_path / "a.tum")])
    b.main(["rpe", str(tmp_path / "a.tum"), str(tmp_path / "a.tum")])
    assert "ATE 0.0 mm" in capsys.readouterr().out
