"""Tests for ch03_lidar.py.  Run:  python3 -m pytest -q docs/scripts

Two tests check the book against the original repo A: one compiles its LDS-006 parser and scan
assembler, one imports its bridge node with stand-ins for the ROS modules. They are skipped when
`_references/` (or g++) is missing. test_deskew_node is skipped without rclpy.
"""
import ctypes
import importlib
import math
import shutil
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parent))
import ch03_lidar as c3  # noqa: E402

REPO_A = Path(__file__).resolve().parents[2] / "_references/esp32-4wd-amr-ros2-humble"
CORE = REPO_A / "firmware_esp32/lib/amr_core/src"
BRIDGE = REPO_A / "ros2_ws/src/amr_lidar_bridge"
T = 1 / c3.SCAN_HZ


def turning(v, w):
    return lambda t: c3.twist_motion(v, w, np.asarray(t))


def test_known_frame():
    # Same bytes as test_lds006_decode_known_frame in repo A.
    f = c3.make_frame(0xA2, 22600, [(1000, 300), (0x7777, 0), (2500, 45), (150, 1)])
    assert f[20] | f[21] << 8 == 0x05D3
    assert c3.decode_frame(f) == (0xA2, 22600, [(1000, 300), (0x7777, 0), (2500, 45), (150, 1)])


def test_checksum_catches_every_single_byte_change():
    f = c3.make_stream(1)[0]
    for i in range(c3.FRAME_SIZE):
        for delta in range(1, 256):
            g = bytearray(f)
            g[i] ^= delta
            assert c3.decode_frame(g) is None


def test_checksum_misses_swapped_bytes():
    f = bytearray(c3.make_frame(0xA0, 0, [(0x1234, 1), (2, 2), (3, 3), (4, 4)]))
    f[4], f[5] = f[5], f[4]
    assert c3.decode_frame(f)[2][0][0] == 0x3412


@pytest.mark.parametrize("flip,drop", [(1e-3, 0), (0, 2e-3), (5e-3, 2e-3)])
def test_resync_never_loses_an_intact_frame(flip, drop):
    stream, intact = c3.corrupt(c3.make_stream(4000, seed=3), flip, drop, seed=5)
    got = iter(c3.parse(c3.Parser(), stream))
    assert all(f in got for f in intact)            # intact is an ordered subsequence of the output


def test_assembler_revolutions_and_nearest_point():
    asm, scans = c3.Assembler(), []
    for k in range(3 * c3.FRAMES_PER_REV + 1):      # one partial turn, then complete ones
        f = c3.decode_frame(c3.make_frame(0xA0 + (k + 40) % 90, 0, [(1000 + k, 0), (0x7777, 0), (90, 0), (8001, 0)]))
        scans.append(asm.feed(f, 0.002 * k))
    scans = [s for s in scans if s]
    assert len(scans) == 2
    t0, dt, r = scans[0]
    assert (t0, dt) == pytest.approx((0.1, 0.18))   # sector 0 first arrives at k = 50
    assert r[0] == pytest.approx(1.050) and np.isinf(r[1:4]).all()
    asm.ranges[0] = 0.5
    asm.feed((0xA1, 0, [(700, 0)] * 4), 1.0)
    asm.feed((0xA1, 0, [(900, 0)] * 4), 1.0)
    assert asm.ranges[4] == pytest.approx(0.7)


@pytest.mark.parametrize("offset,cw", [(0, False), (90, False), (-30, False), (0, True), (45, True)])
def test_ray_phase_inverts_the_bin_mapping(offset, cw):
    phase = c3.ray_phase(offset_deg=offset, clockwise=cw)
    for k in range(360):
        assert phase[c3.bin_index(k, offset_deg=offset, clockwise=cw)] == pytest.approx(k / 360)


def test_clock_offset_is_within_its_bound():
    rng = np.random.default_rng(0)
    for _ in range(200):
        true, up, work, down = rng.uniform(-50, 50), *rng.uniform(0, 0.02, 3)
        est, bound = c3.clock_offset(1.0, 1.0 + up + true, 1.0 + up + work + true, 1.0 + up + work + down)
        assert abs(est - true) <= bound + 1e-9
        assert est - true == pytest.approx((up - down) / 2, abs=1e-9)


def test_interpolate_across_the_heading_wrap_and_out_of_range():
    times, poses = np.array([0.0, 1.0]), np.array([[0, 0, 3.1], [1, 0, -3.1]])
    assert abs(c3.interpolate(0.5, times, poses)[2]) == pytest.approx(math.pi)
    with pytest.raises(ValueError):
        c3.interpolate(1.1, times, poses)


@pytest.mark.parametrize("v,w", [(0.3, 0.0), (0.0, 0.4), (0.3, -0.4), (0.4, 3.0)])
def test_deskew_is_exact_for_the_true_motion(v, w):
    t, laser, raw = c3.true_scan(turning(v, w), 0.0, T)
    fixed = c3.deskew(raw, t, T / 2, turning(v, w))
    assert c3.endpoint_error(fixed, turning(v, w)(T / 2), laser, raw).max() < 1e-12


def test_first_order_skew():
    v, w, dt = 0.3, 0.4, 1e-3
    p = np.array([[2.0, 1.0], [-1.0, 3.0]])
    exact = c3.deskew(p, np.full(2, dt), 0.0, turning(v, w)) - p
    x_l = c3.MOUNT[0]
    first = dt * np.column_stack([v - w * p[:, 1], w * (x_l + p[:, 0])])
    assert exact == pytest.approx(first, abs=1e-6)


def test_constant_twist_deskew_ignores_a_common_clock_error():
    t, _, raw = c3.true_scan(turning(0.3, 0.4), 0.0, T)
    a = c3.deskew(raw, t, T / 2, turning(0.3, 0.4))
    b = c3.deskew(raw, t + 0.05, T / 2 + 0.05, turning(0.3, 0.4))
    assert a == pytest.approx(b, abs=1e-12)


def test_stamp_choice_when_nothing_is_deskewed():
    s = c3.scenario(0.0, 0.4)
    assert s["raw, stamp = middle"][1] == pytest.approx(s["raw, stamp = start"][1] / 2, rel=0.01)
    assert math.degrees(s["raw, stamp = start"][2]) == pytest.approx(-math.degrees(0.4 * T / 2), abs=0.3)
    assert s["de-skew, reversed order"][1] == pytest.approx(2 * s["raw, stamp = middle"][1], rel=0.01)
    assert s["de-skew, yaw rate +5 %"][0] == pytest.approx(0.05 * s["raw, stamp = middle"][0], rel=0.01)


def test_30_hz_odometry_is_enough_while_accelerating():
    s = c3.scenario(0.0, 0.0, v_acc=0.8, w_acc=2.0)
    assert s["de-skew, /odom 30 Hz"][1] < 1e-3
    assert s["de-skew, constant twist"][1] > 30e-3


def test_rebinning_keeps_ranges_and_rounds_angles():
    _, _, raw = c3.true_scan(turning(0, 0), 0.0, T)
    r = c3.to_ranges(raw)
    assert np.isfinite(r).all()
    assert c3.to_points(r) == pytest.approx(raw, abs=1e-9)


def test_deskew_node():
    """Feeds the node directly, without spinning. Needs a sourced ROS 2 environment."""
    rclpy = pytest.importorskip("rclpy")
    from nav_msgs.msg import Odometry
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan

    from ch03_deskew_node import DeskewNode
    move, t0 = turning(0.3, 0.4), 1_750_000_000_000_000_000
    _, _, raw = c3.true_scan(move, 0.0, T)
    rclpy.init()
    try:
        node = DeskewNode()
        node.pub = MagicMock()
        scan = LaserScan(scan_time=T, ranges=np.hypot(*raw.T).astype(np.float32).tolist())
        scan.header.stamp = Time(nanoseconds=t0).to_msg()
        for k in range(-1, 8):                            # /odom at 30 Hz, the scan arrives early
            if k == 2:
                node.on_scan(scan)
            assert node.pub.publish.called == (k / 30 > T + 1 / 30)
            x, y, th = map(float, move(k / 30))
            odom = Odometry()
            odom.header.stamp = Time(nanoseconds=t0 + round(k / 30 * 1e9)).to_msg()
            odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
            odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = math.sin(th / 2), math.cos(th / 2)
            node.on_odom(odom)
        out = node.pub.publish.call_args[0][0]
    finally:
        rclpy.shutdown()
    assert Time.from_msg(out.header.stamp).nanoseconds - t0 == pytest.approx(T / 2 * 1e9, abs=10)
    _, _, ideal = c3.true_scan(lambda t: move(np.full_like(t, T / 2)), 0.0, T)
    ideal, r = np.hypot(*ideal.T), np.array(out.ranges)
    ok = np.isfinite(r)
    assert ok.sum() > 350
    assert np.median(np.abs(r - ideal)[ok]) < 0.3 * np.median(np.abs(np.hypot(*raw.T) - ideal))


@pytest.mark.skipif(not CORE.exists() or shutil.which("g++") is None, reason="needs _references/ and g++")
def test_matches_repo_a_cpp(tmp_path):
    (tmp_path / "wrap.cpp").write_text("""
#include "amr_lds006.h"
#include "amr_scan_packet.h"
extern "C" int parse(const uint8_t* in, int n, int* out, int* bad) {
  amr::Lds006Parser p; amr::Lds006Frame f; int k = 0;
  for (int i = 0; i < n; ++i) if (p.push(in[i], f)) {
    int* o = out + 10 * k++;
    o[0] = f.index; o[1] = f.speed;
    for (int j = 0; j < 4; ++j) { o[2 + 2 * j] = f.distance_mm[j]; o[3 + 2 * j] = f.reflectivity[j]; }
  }
  *bad = p.checksumErrors();
  return k;
}
extern "C" void assemble(const int* frames, int n, int bins, float offset, int cw, int* mm) {
  amr::ScanAssemblerConfig c;
  c.bins = bins; c.range_min_m = 0.12f; c.range_max_m = 8.0f; c.yaw_offset_deg = offset; c.clockwise = cw;
  amr::ScanAssembler s(c);
  for (int i = 0; i < n; ++i) for (int j = 0; j < 4; ++j) {
    const int d = frames[10 * i + 2 + 2 * j];
    if (amr::lds006DistanceValid(d)) s.addPoint((frames[10 * i] - 0xA0) * 4.0f + j, d, 0);
  }
  for (int i = 0; i < bins; ++i) mm[i] = s.rangeMm(i);
}
""", encoding="utf-8")
    lib_path = tmp_path / "liblidar.so"
    subprocess.run(["g++", "-std=c++17", "-O1", "-shared", "-fPIC", f"-I{CORE}", str(tmp_path / "wrap.cpp"),
                    str(CORE / "amr_lds006.cpp"), str(CORE / "amr_scan_packet.cpp"), "-o", str(lib_path)],
                   check=True)
    lib = ctypes.CDLL(str(lib_path))

    rng = np.random.default_rng(7)
    stream, _ = c3.corrupt(c3.make_stream(3000, seed=8), 0.01, 0.003, seed=9)
    stream = rng.bytes(500) + stream + bytes([0xFA] * 60) + stream[:5000]
    out, bad = np.zeros((4000, 10), np.int32), ctypes.c_int()
    n = lib.parse(stream, len(stream), out.ctypes.data_as(ctypes.c_void_p), ctypes.byref(bad))
    parser = c3.Parser()
    book = c3.parse(parser, stream)
    assert [[i, s, *(x for pt in pts for x in pt)] for i, s, pts in book] == out[:n].tolist()
    assert parser.bad == bad.value > 0

    points = rng.integers(0, 9000, (180, 4))
    points[rng.random(points.shape) < 0.1] = 0x7777
    frames = np.zeros((180, 10), np.int32)
    frames[:, 0] = 0xA0 + np.arange(180) % 90
    frames[:, 2::2] = points
    for bins, offset, cw in ((360, 0, 0), (360, 2.5, 0), (360, -90.25, 1), (240, 0.75, 0), (720, 180, 1)):
        mm = np.zeros(bins, np.int32)
        lib.assemble(frames.ctypes.data_as(ctypes.c_void_p), 180, bins, ctypes.c_float(offset), cw,
                     mm.ctypes.data_as(ctypes.c_void_p))
        asm = c3.Assembler(bins, offset, bool(cw))
        for row, p in zip(frames, points):
            asm.last = None                              # one long scan: no revolution split
            asm.feed((int(row[0]), 0, [(int(d), 0) for d in p]), 0.0)
        assert np.where(np.isinf(asm.ranges), 0, asm.ranges * 1000) == pytest.approx(mm, abs=1e-6)


@pytest.mark.skipif(not BRIDGE.exists(), reason="needs _references/")
def test_repo_a_bridge_stamps(monkeypatch):
    """Facts quoted in section 3.4: time_increment is 0 and the fallback stamp is the receive time."""
    for name in ("rclpy", "rclpy.executors", "rclpy.qos", "builtin_interfaces", "sensor_msgs"):
        monkeypatch.setitem(sys.modules, name, MagicMock())
    monkeypatch.setitem(sys.modules, "rclpy.node", SimpleNamespace(Node=object))
    monkeypatch.setitem(sys.modules, "builtin_interfaces.msg", SimpleNamespace(Time=SimpleNamespace))
    monkeypatch.setitem(sys.modules, "sensor_msgs.msg",
                        SimpleNamespace(LaserScan=lambda: SimpleNamespace(header=SimpleNamespace())))
    monkeypatch.syspath_prepend(str(BRIDGE))
    node = importlib.import_module("amr_lidar_bridge.bridge_node")
    packet = importlib.import_module("amr_lidar_bridge.packet")

    now, start = 1_750_000_000_218_000_000, 1_750_000_000_000_000_000
    raw = dict(stamp_ns=start, scan_time=T)
    synced = packet.decode(packet.encode([1000] * 360, ros_time=True, **raw))
    unsynced = packet.decode(packet.encode([1000] * 360, ros_time=False, **raw))
    assert node.select_stamp_ns(now, synced, True, 1.0)[0] == start
    assert node.select_stamp_ns(now, unsynced, True, 1.0)[0] == now
    msg = node.scan_to_msg(synced, "laser_frame", start)
    assert msg.time_increment == 0.0 and msg.scan_time == pytest.approx(T)
