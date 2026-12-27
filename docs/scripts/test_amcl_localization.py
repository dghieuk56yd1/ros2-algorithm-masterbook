"""Tests for amcl_localization.py.  Run:  python3 -m pytest -q docs/scripts

The tests that use the fixture `nav2` compare the book with the compiled libraries of nav2_amcl through
amcl_nav2.cpp; test_real_amcl_node runs the node itself with the parameters of repo A. They need a
sourced ROS 2 Humble with nav2_amcl and a C++ compiler, and are skipped otherwise.
"""
import ctypes
import math
import os
import re
import shutil
import signal
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import lidar_scan as c3  # noqa: E402
import amcl_localization as c4  # noqa: E402

PARAMS = HERE.parents[1] / "_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml"
PREFIXES = [Path(p) for v in ("AMENT_PREFIX_PATH", "CONDA_PREFIX") for p in os.environ.get(v, "").split(":") if p]
PREFIX = next((p for p in PREFIXES if (p / "lib/nav2_amcl/amcl").exists()), None)
CIRCLE = dict(laps=1, segments=c4.CIRCLE)


@pytest.fixture
def rng():
    return np.random.default_rng(0)


@pytest.fixture(scope="module")
def field():
    return c4.Field(c4.grid_map(), c4.RES, c4.ORIGIN)


@pytest.fixture(scope="module")
def scan():
    """Noise-free scan from the origin, robot at rest."""
    return c3.true_scan(lambda t: np.zeros((3,) + np.shape(t)), 0.0, c4.T)[2]


def test_field_is_exact_distance(rng):
    occ = rng.random((40, 60)) < 0.01
    j, i = np.nonzero(occ)
    y, x = np.mgrid[:40, :60]
    brute = 0.05 * np.hypot(x[..., None] - i, y[..., None] - j).min(axis=2)
    f = c4.Field(occ, 0.05, (1.0, -2.0), d_max=0.6)
    assert f.dist == pytest.approx(np.minimum(brute, 0.6))
    assert f(np.array([1.0 + 0.05 * 7.5]), np.array([-2.0 + 0.05 * 3.5]))[0] == f.dist[3, 7]
    assert f(np.array([0.99, 99.0]), np.array([-1.0, -1.0])).tolist() == [0.6, 0.6]       # outside the map


def test_motion_noise(rng):
    a1, a2, a3, a4 = 0.2, 0.1, 0.05, 0.02
    p = c4.sample_motion(np.zeros((200000, 3)), (0, 0, 0), (0.3, 0, 0), (a1, a2, a3, a4), rng)
    assert p.mean(0) == pytest.approx([0.3, 0, 0], abs=3e-3)
    assert p[:, 0].std() == pytest.approx(math.sqrt(a3) * 0.3, rel=0.02)       # alpha is a ratio of variances
    assert p[:, 2].std() == pytest.approx(math.sqrt(2 * a2) * 0.3, rel=0.02)
    back = c4.sample_motion(np.zeros((200000, 3)), (0, 0, 0), (-0.3, 0, 0), (a1, a2, a3, a4), rng)
    assert c4.wrap(back[:, 2]).std() == pytest.approx(p[:, 2].std(), rel=0.02)  # reversing adds no turn noise
    spin = c4.sample_motion(np.zeros((200000, 3)), (0, 0, 1.0), (0, 0, 1.4), (a1, a2, a3, a4), rng)
    assert spin[:, 2].mean() == pytest.approx(0.4, abs=3e-3)
    assert spin[:, 2].std() == pytest.approx(math.sqrt(a1) * 0.4, rel=0.02)


def test_scores_worked_example(field):
    q = c4.beam_scores(np.array([[1.0, 0.5, math.radians(30)]]), np.array([[0.0, 2.0]]), field, 0.5, 0.5, 0.2)
    assert q[0, 0] == pytest.approx(0.5 * math.exp(-0.125) + 0.0625)


def test_weights_prefer_the_true_pose(field, scan):
    poses = np.array([(0, 0, 0), (0.1, 0, 0), (0, 0, 0.1), (0.3, 0.3, 1.0)])
    q = c4.beam_scores(poses, c4.pick_beams(scan, 60), field, 0.5, 0.5, 0.2)
    soft, sharp = c4.likelihood(q), c4.likelihood(q, "product")
    assert soft.argmax() == sharp.argmax() == 0
    assert soft.max() / soft.min() < 11.6 < sharp.max() / sharp.min()


def test_kld_limit_keeps_the_error_bound(rng):
    assert c4.kld_limit([1, 2, 1000], 0.05, 0.99, 500, 2000).tolist() == [2000, 500, 2000]
    for z in (0.99, 2.326):
        n = int(c4.kld_limit(50, 0.05, z, 1, 10**6))
        f = rng.multinomial(n, np.full(50, 0.02), size=20000) / n
        kl = np.sum(np.where(f > 0, f * np.log(np.maximum(f, 1e-300) * 50), 0), axis=1)
        # The chi-square law behind the bound is asymptotic: here 82 % is reached instead of 83.9 %.
        assert np.mean(kl <= 0.05) == pytest.approx(0.5 * (1 + math.erf(z / math.sqrt(2))), abs=0.03)


def test_resample(rng):
    poses = np.column_stack([np.arange(4) * 2.0, np.zeros((4, 2))])
    new = c4.resample(poses, np.array([0.0, 1.0, 3.0, 0.0]), 0.05, 0.99, 8000, 9000, rng)
    assert len(new) == 8001 and set(new[:, 0]) == {2.0, 4.0}
    assert np.mean(new[:, 0] == 4.0) == pytest.approx(0.75, abs=0.02)
    tight = np.full((10, 3), 0.1)
    assert len(c4.resample(tight, np.ones(10), 0.05, 0.99, 500, 2000, rng)) == 2000        # a single bin
    lost = c4.resample(poses, np.ones(4), 0.05, 0.99, 5000, 5001, rng, 0.3, lambda n: np.full((n, 3), 99.0))
    assert np.mean(lost[:, 0] == 99.0) == pytest.approx(0.3, abs=0.02)


def test_estimate_uses_the_heaviest_cluster(rng):
    near = np.array([1.0, 1.0, 0.5]) + 0.05 * rng.standard_normal((600, 3))
    far = np.array([-2.0, 1.0, 2.0]) + 0.05 * rng.standard_normal((400, 3))
    assert c4.estimate(np.vstack([far, near])) == pytest.approx(near.mean(0), abs=1e-3)


def test_map_to_odom():
    est, odom = (2.10, 0.90, math.radians(95)), (2.05, 0.80, math.radians(92))
    mo = c4.compose(est, c4.invert(odom))
    assert c4.compose(mo, odom) == pytest.approx(est)
    assert mo == pytest.approx((0.0947, -0.0062, math.radians(3)), abs=1e-4)


def test_filter_corrects_odometry():
    drive = c4.Drive()
    assert c4.error(drive.odom[-1], drive.true[-1])[0] > 0.3
    r = c4.track()
    assert r[20:, 1].max() < 0.10 and np.degrees(r[20:, 2]).max() < 5
    assert np.median(r[:, 4]) > 0.98


def test_initial_covariance_speeds_up_recovery():
    kw = dict(drive=CIRCLE, placed=(0.5, -0.3, 0.0))
    point, spread = (np.median([c4.settle_time(c4.track(seed=s, std=std, **kw)) for s in range(5)])
                     for std in ((0, 0, 0), c4.INIT_STD))
    assert spread < 0.5 * point


def test_kidnapped_robot_stays_lost_without_recovery():
    r = c4.track(drive=dict(laps=2, segments=c4.CIRCLE), kidnap=(8.0, (-1.2, 1.0, 2.0)))
    assert r[r[:, 0] < 7.5, 1].max() < 0.1 < 0.5 < r[-1, 1]
    assert np.median(r[r[:, 0] < 7.5, 4]) > 0.98 and np.median(r[r[:, 0] > 12, 4]) < 0.8


# ---- Against nav2_amcl ----

def dbl(a):
    return a.ctypes.data_as(ctypes.POINTER(ctypes.c_double))


def cd(*values):
    return [ctypes.c_double(v) for v in values]


@pytest.fixture(scope="module")
def nav2(tmp_path_factory):
    cxx = shutil.which(os.environ.get("CXX", "g++"))
    if PREFIX is None or cxx is None:
        pytest.skip("needs nav2_amcl (ROS 2 Humble) and a C++ compiler")
    out = tmp_path_factory.mktemp("amcl") / "libamcl.so"
    subprocess.run([cxx, "-std=c++17", "-shared", "-fPIC", HERE / "amcl_nav2.cpp", "-o", out,
                    f"-I{PREFIX}/include/nav2_amcl", f"-I{PREFIX}/include", f"-L{PREFIX}/lib",
                    f"-Wl,-rpath,{PREFIX}/lib", "-Wl,--allow-shlib-undefined",
                    "-lpf_lib", "-lmap_lib", "-lsensors_lib", "-lmotions_lib"], check=True)
    return ctypes.CDLL(str(out))


def nav2_weights(lib, poses, ranges, model=0, shift=0.0, beams=60):
    occ = np.ascontiguousarray(c4.grid_map(), np.int8)
    poses, w, averages = np.ascontiguousarray(poses, float), np.zeros(len(poses)), np.zeros(2)
    lib.amcl_weights(occ.ctypes.data_as(ctypes.c_char_p), occ.shape[1], occ.shape[0],
                     *cd(c4.RES, c4.ORIGIN[0] + shift, c4.ORIGIN[1] + shift, c4.D_MAX), dbl(poses), len(poses),
                     dbl(np.array(c3.MOUNT)), dbl(np.ascontiguousarray(ranges, float)), len(ranges),
                     *cd(2 * math.pi / len(ranges), c4.R_MAX), beams, *cd(0.5, 0.5, 0.2), model, dbl(w), dbl(averages))
    return w, averages


def nav2_resample(lib, poses, w, n_min, n_max, z=0.99, averages=(0.0, 0.0)):
    poses, w = np.ascontiguousarray(poses, float), np.ascontiguousarray(w, float)
    out, info, best, avg = np.zeros((n_max + 1, 3)), (ctypes.c_int * 3)(), np.zeros(3), np.array(averages, float)
    n = lib.amcl_resample(dbl(poses), dbl(w), len(poses), n_min, n_max, *cd(0.05, z), dbl(avg), dbl(out), info, dbl(best))
    return out[:n], list(info), avg, best


def test_nav2_field(nav2):
    """nav2_amcl spreads distances from cell to cell, so a few cells are slightly too far; never too near."""
    occ = np.ascontiguousarray(c4.grid_map(), np.int8)
    out = np.zeros(occ.shape)
    nav2.amcl_field(occ.ctypes.data_as(ctypes.c_char_p), occ.shape[1], occ.shape[0], *cd(c4.RES, c4.D_MAX), dbl(out))
    extra = out - c4.Field(occ > 0, c4.RES, c4.ORIGIN).dist
    assert -1e-9 < extra.min() and extra.max() < 0.1 * c4.RES and np.mean(extra > 1e-9) < 1e-3


@pytest.mark.parametrize("model, name", [(0, "nav2"), (1, "product")])
def test_nav2_weights(nav2, field, rng, model, name):
    """Same weights once the map is shifted by half a cell: nav2_amcl puts cell centres at origin + i * res."""
    poses = np.column_stack([rng.uniform(-1, 3, 50), rng.uniform(-1, 1.5, 50), rng.uniform(-3, 3, 50)])
    ranges = rng.uniform(0.2, 4, c3.N_BINS)
    ranges[::9] = 9.0                                           # beyond the maximum range: ignored
    p = c3.to_points(ranges)
    w = c4.likelihood(c4.beam_scores(poses, c4.pick_beams(p, 60), field, 0.5, 0.5, 0.2), name)
    assert nav2_weights(nav2, poses, ranges, model, shift=c4.RES / 2)[0] == pytest.approx(w / w.sum(), rel=1e-6)
    assert nav2_weights(nav2, poses, ranges, model)[0] != pytest.approx(w / w.sum(), rel=1e-3)


@pytest.mark.parametrize("delta", [(0.1, 0, 0), (-0.1, 0, 0), (0, 0, 0.15), (0.1, 0.004, 0.08), (0.005, 0, 0.15)])
def test_nav2_motion(nav2, rng, delta):
    alpha = np.array([0.2, 0.1, 0.05, 0.02])
    theirs = np.zeros((200000, 3))
    nav2.amcl_motion(dbl(theirs), len(theirs), dbl(np.array(delta, float)), dbl(np.array(delta, float)), dbl(alpha))
    ours = c4.sample_motion(np.zeros_like(theirs), (0, 0, 0), delta, alpha, rng)
    theirs[:, 2], ours[:, 2] = c4.wrap(theirs[:, 2]), c4.wrap(ours[:, 2])
    assert theirs.mean(0) == pytest.approx(ours.mean(0), abs=1e-3)
    assert theirs.std(0) == pytest.approx(ours.std(0), rel=0.02, abs=2e-5)


def test_nav2_resampling(nav2):
    for k in (2, 10, 50, 181):
        for z in (0.99, 2.326):
            poses = np.column_stack([np.arange(k) * 2.0, np.zeros((k, 2))])
            out, (bins, _, _), _, _ = nav2_resample(nav2, poses, np.full(k, 1 / k), 1, 5000, z)
            assert len(out) == c4.kld_limit(bins, 0.05, z, 1, 5000) + 1
    one_bin, _, _, _ = nav2_resample(nav2, np.full((10, 3), 0.1), np.full(10, 0.1), 500, 2000)
    assert len(one_bin) == 2000
    poses = np.column_stack([np.arange(1000) * 2.0, np.zeros((1000, 2))])
    out, _, _, _ = nav2_resample(nav2, poses, np.full(1000, 1e-3), 1000, 1000)
    assert len(np.unique(out[:, 0])) == pytest.approx(1000 * (1 - math.exp(-1)), abs=40)   # multinomial


def test_nav2_estimate(nav2, rng):
    a = np.array([1.0, 1.0, 0.5]) + 0.05 * rng.standard_normal((600, 3))
    b = np.array([-2.0, 1.0, 2.0]) + 0.05 * rng.standard_normal((400, 3))
    out, info, _, best = nav2_resample(nav2, np.vstack([a, b]), np.full(1000, 1e-3), 500, 2000)
    assert info[1] == 2 and best == pytest.approx(c4.estimate(out), abs=1e-6)
    yaw = c4.wrap(np.pi + 0.1 * rng.standard_normal(1000))      # bins do not wrap at +-pi: one cloud, two clusters
    poses = np.column_stack([0.25 + 0.02 * rng.standard_normal((1000, 2)), yaw])
    assert nav2_resample(nav2, poses, np.full(1000, 1e-3), 500, 2000)[1][1] == 2


def test_nav2_recovery_depends_on_particle_count(nav2, scan):
    ranges = np.hypot(*scan.T)
    avg = [nav2_weights(nav2, np.zeros((n, 3)), ranges, shift=c4.RES / 2)[1][1] for n in (500, 2000)]
    assert avg[0] / avg[1] == pytest.approx(4, rel=1e-6)        # same fit, average four times smaller
    poses = np.column_stack([np.arange(20) * 2.0, np.zeros((20, 2))])
    out, info, after, _ = nav2_resample(nav2, poses, np.full(20, 0.05), 1500, 2000, averages=(1.0, 0.6))
    assert info[2] / len(out) == pytest.approx(0.4, abs=0.05) and after.tolist() == [0.0, 0.0]
    assert nav2_resample(nav2, poses, np.full(20, 0.05), 1500, 2000, averages=(0.6, 1.0))[1][2] == 0


def test_real_amcl_node():
    """nav2_amcl with nav2_params.yaml of repo A follows the simulated robot (about 10 s)."""
    pytest.importorskip("rclpy")
    if PREFIX is None or not PARAMS.exists():
        pytest.skip("needs nav2_amcl and _references/")
    env = {**os.environ, "ROS_DOMAIN_ID": "97", "ROS_LOCALHOST_ONLY": "1"}
    amcl = subprocess.Popen([PREFIX / "lib/nav2_amcl/amcl", "--ros-args", "--params-file", PARAMS,
                             "-p", "use_sim_time:=true"], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        out = subprocess.run([sys.executable, HERE / "amcl_fake_robot.py", "--path", "circle", "--laps", "1",
                              "--rate", "3", "--stamp", "deskewed"], env=env, capture_output=True, text=True, timeout=60)
    finally:
        amcl.send_signal(signal.SIGINT)
        amcl.wait(timeout=20)
    assert out.returncode == 0, out.stderr
    assert float(re.search(r"position error rms ([\d.]+)", out.stdout)[1]) < 80
    assert float(re.search(r"heading error rms ([\d.]+)", out.stdout)[1]) < 4
