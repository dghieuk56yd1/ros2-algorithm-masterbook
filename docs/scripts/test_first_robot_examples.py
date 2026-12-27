"""Numbers of the worked steps and self-check answers in chapters 1 to 4 (steps 4 to 7 of the roadmap).

Run:  python3 -m pytest -q docs/scripts/test_first_robot_examples.py
The algorithms themselves are tested in test_ch01 ... test_ch04; here each value printed in the text is recomputed
with the code of the chapter. Requires numpy.
"""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import diff_drive as c1  # noqa: E402
import wheel_pid as c2  # noqa: E402
import lidar_scan as c3  # noqa: E402
import amcl_localization as c4  # noqa: E402

R, L = c1.R, c1.L
TICK = 2 * math.pi * R / 800                     # wheel travel per tick [m]
TARGET = 0.2 / R                                 # wheel speed at 0.2 m/s [rad/s]
SCAN = 1 / c3.SCAN_HZ


def close(a, b, tol):
    assert np.allclose(a, b, rtol=0, atol=tol), (a, b)


# ---- Chapter 7 ----

def test_1_2_wheel_speeds():
    for cmd, wheels in [((0.2, 0), (3.636, 3.636)), ((0, 1), (-2.027, 2.027)), ((0.2, 0.5), (2.623, 4.650)),
                        ((0.2, 2 * 0.2 / L), (0, 7.273)), ((-0.2, 0.5), (-4.65, -2.62))]:
        close(c1.inverse(*cmd), wheels, 6e-3)
    close(2 * 0.2 / L, 1.794, 5e-4)
    close(0.2885 * 0.5 / R, 2.6227, 5e-5)                                # left wheel on its own circle
    close(TARGET * 60 / (2 * math.pi), 34.7, 0.05)                       # rpm
    v, w = c1.forward(3, 5)
    close((v, w, v / w), (0.22, 0.493, 0.446), 5e-4)
    close(c1.limit_wheels(*c1.inverse(0.4, -3.0), 10.0), (10.0, 0.892), 5e-4)


def test_1_3_odometry_by_hand():
    dl, dr = 40 * TICK, 72 * TICK
    ds, dth = (dl + dr) / 2, (dr - dl) / L
    h, th = dth / 2, math.radians(30)
    close((h, c1.sinc(h)), (0.030993, 0.99984), 5e-6)
    chord = ds * c1.sinc(h)
    close(chord, 0.024186, 5e-7)
    close((th + h, math.degrees(th + h), math.degrees(th + dth)), (0.554592, 31.776, 33.55), 5e-3)
    close((chord * math.cos(th + h), chord * math.sin(th + h)), (0.020561, 0.012736), 6e-7)
    close(800 * TICK, 0.3456, 5e-5)
    x, y, spin = c1.odom_step((0.0, 0.0, 0.0), -100 * TICK, 100 * TICK)
    close((x, y, spin, math.degrees(spin)), (0, 0, 0.3874, 22.2), 5e-2)
    assert c1.tick_delta(-2147483646, 2147483640) == 10


def test_1_3_heading_updated_too_early():
    n, v, w = 157, 0.2, 0.5
    dt = math.pi / 2 / w / n
    a, b = (v - w * L / 2) * dt, (v + w * L / 2) * dt
    good = bad = (0.0, 0.0, 0.0)
    for _ in range(n):
        good = c1.odom_step(good, a, b)
        x, y, _ = c1.odom_step((bad[0], bad[1], bad[2] + (b - a) / L), a, b)
        bad = x, y, bad[2] + (b - a) / L
    close(math.dist(good[:2], bad[:2]), 5.7e-3, 5e-5)


def test_1_4_covariance():
    P = c1.cov_step(np.zeros((3, 3)), 0.0, 0.004, 0.004, 1e-5)
    close(P[0, 0], 2e-8, 1e-12)
    close(P[2, 2], 1.609e-6, 5e-10)
    close(np.sqrt([P[0, 0], P[2, 2]]), (0.141e-3, 1.27e-3), 5e-6)
    close(math.degrees(math.sqrt(500 * P[2, 2])), 1.625, 5e-4)
    P2, P8 = c1.propagate(0.004, 0.004, 500, 1e-5), c1.propagate(0.004, 0.004, 2000, 1e-5)
    close(P2[1, 2] / math.sqrt(P2[1, 1] * P2[2, 2]), 0.87, 5e-3)
    close(np.sqrt(np.diag(P8) / np.diag(P2)), (2, 8, 2), 1e-3)
    close(np.sqrt(np.diag(P8))[:2], (6.3e-3, 0.262), 3e-4)
    close(math.degrees(math.sqrt(1.625**2)), 93, 0.2)                    # degrees squared read as rad^2


def test_1_5_calibration():
    close(c1.calibrate_radius(R, 3.0, 3.06), 0.0561, 1e-9)
    close(c1.calibrate_separation(L, 9.8, 10.0), 0.2185, 5e-5)
    for d, y in ((3.0, 0.10), (1.5, 0.025)):
        dth = 2 * math.atan2(y, d)
        length = math.hypot(d, y) / c1.sinc(dth / 2)
        eps = L * dth / (2 * length)
        close(eps, 0.0025, 3e-5)
        close(c1.radius_ratio(d, y), (1 + eps) / (1 - eps), 1e-12)
        if d == 3.0:
            close((dth, length), (0.06664, 3.0022), 5e-5)
            close(eps, 0.002475, 5e-7)
    close(math.degrees(2 * math.pi * 0.03), 11, 0.3)                     # one turn with L off by 3 %


# ---- Chapter 8 ----

def test_2_2_motor_model():
    gain = (10.0007 - 3.8464) / 0.40
    close((gain, 0.60 - 3.8464 / gain), (15.386, 0.350), 5e-4)
    close(0.35 + 5 / c2.K, 0.675, 1e-9)
    low_k, low_u0 = 0.8 * c2.K, 0.35 / 0.8                               # battery 20 % down
    close((low_k, low_u0, low_k * (0.675 - low_u0), low_u0 + 5 / low_k), (12.31, 0.4375, 2.92, 0.844), 5e-3)
    close(low_k * (c2.feedforward(TARGET) - low_u0), 1.83, 5e-3)
    close([1 - math.exp(-n) for n in (1, 2, 3, 5)], (0.63, 0.86, 0.95, 0.993), 5e-3)


def test_2_3_speed():
    q = c2.Q_EDGE / c2.T
    close((4 * q, 5 * q, c2.Q_EDGE / 0.01, c2.Q_EDGE / 0.04), (3.14, 3.93, 1.571, 0.393), 5e-3)
    close(5 * c2.Q_EDGE / 0.0216, 3.636, 5e-4)
    est, count = c2.CountSpeed(), 0
    est.w = TARGET
    for n, expected in ((5, 3.782), (4, 3.462), (5, 3.694), (5, 3.811), (4, 3.476)):
        count += n
        close(est.update(count, c2.T), expected, 6e-4)
    close(10 + 20 * 0.95 / 0.05, 390, 1e-9)


def test_2_4_start_from_rest_with_pid_only():
    ctrl, wheel, speed, rows = c2.PlainPid(), c2.Wheel(), c2.CountSpeed(), []
    for _ in range(12):
        w, y = wheel.w, speed.update(wheel.edges, c2.T)
        duty = ctrl.update(TARGET, y, c2.T)
        rows.append((y, c2.KP * (TARGET - y), ctrl.pid.i, duty, w))
        wheel.step(duty)
    for k, row in {0: (0, 0.182, 0.044, 0.225, 0), 1: (0, 0.182, 0.087, 0.269, 0), 2: (0, 0.182, 0.131, 0.313, 0),
                   3: (0, 0.182, 0.175, 0.356, 0), 7: (0.393, 0.162, 0.344, 0.507, 0.83),
                   11: (1.841, 0.090, 0.461, 0.551, 2.14)}.items():
        close(rows[k], row, 6e-3)
    t, w, _, _ = c2.simulate(c2.PlainPid(), lambda t: TARGET, 3.0)
    close(t[np.argmax(w >= 0.9 * TARGET)], 0.38, 0.011)


def test_2_4_gains():
    close(c2.gains(c2.K, c2.TAU, 9, 1), (0.0286, 0.421), 5e-4)
    assert c2.KP * TARGET < c2.U0                                        # P alone cannot start the wheel
    close(0.002 * 3.6 / c2.T, 0.36, 1e-9)


def test_2_5_feedforward_and_windup():
    close((c2.feedforward(2.0), c2.feedforward(-2.0)), (0.48, -0.48), 1e-9)
    base = c2.feedforward(TARGET) + c2.KP * TARGET
    close((base, 1 - base), (0.7682, 0.2318), 5e-5)
    close(c2.I_MAX / (c2.KI * TARGET), 0.37, 5e-3)
    close(0.05 / (c2.KI * c2.T), 4.17, 5e-3)


# ---- Chapter 9 ----

def test_3_2_bytes():
    assert int.from_bytes(b"\xe8\x03", "little") == 1000 and int.from_bytes(b"\xe8\x03", "big") == 59395
    assert int.from_bytes(b"\xf4\x01", "little") == 500 and int.from_bytes(b"\x10\x27", "little") == 10000
    assert (250).to_bytes(2, "little") == b"\xfa\x00"
    assert 4 * (0xB4 - 0xA0) == 80
    p = [(256 - abs(q - 255)) / 256**2 for q in range(511)]
    close((sum(p), sum(x * x for x in p)), (1, (2 * 256**2 + 1) / (3 * 256**3)), 1e-12)
    bits = c3.FRAMES_PER_REV * c3.FRAME_SIZE * 10
    close((bits * 10, bits / 10 * c3.SCAN_HZ), (198000, 9500), 10)


def test_3_2_one_lost_byte_costs_one_frame():
    frames = [c3.make_frame(0xA0 + c, 0, [(1000 + c, 300)] * 4) for c in range(12)]
    stream = b"".join(bytes(f) if c != 7 else bytes(f[:10]) + bytes(f[11:]) for c, f in enumerate(frames))
    parser = c3.Parser()
    got = [f[0] - 0xA0 for f in map(parser.push, stream) if f]
    assert got == [c for c in range(12) if c != 7]


def test_3_3_ray_index_and_mount():
    assert c3.bin_index(350, offset_deg=15) == 5 and c3.bin_index(30, clockwise=True) == 330
    close(c3.apply(c3.MOUNT, np.array([[0.0, 1.0]])), [[0.128, 1.0]], 1e-12)
    close(3 / 90 * SCAN, 0.007, 1e-4)


def test_3_4_time_stamps():
    start = c3.scan_start(None, 100.0, SCAN, synced=False, latency=0.01)
    close((start, start + c3.ray_phase()[180] * SCAN), (99.7817, 99.8858), 1e-4)
    close(c3.clock_offset(0.0, 0.012, 0.012, 0.016), (0.004, 0.008), 1e-12)     # true offset 0
    close((math.degrees(0.4 * 0.004), math.degrees(0.4 * 0.218)), (0.09, 5.0), 5e-3)
    close(3 * math.tan(math.radians(5)), 0.26, 5e-3)


def test_3_5_deskew_by_hand():
    move = c3.twist_motion(0.2, 0.4, -SCAN / 4)
    close((move[0], move[2], math.degrees(move[2])), (-0.0104, -0.02083, -1.19), 5e-3)
    body = c3.apply(move, c3.apply(c3.MOUNT, np.array([[0.0, 3.0]])))
    close(body, [[0.1801, 2.9968]], 5e-5)
    close(c3.apply(c3.invert(c3.MOUNT), body), [[0.0521, 2.9968]], 6e-5)
    close((0.3 * SCAN, 0.05 / (0.2 * SCAN), math.degrees(0.4 * 0.05)), (0.0625, 1.2, 1.146), 1e-3)


# ---- Chapter 12 ----

DOOR = np.where([True, True, False, True, False], 0.8, 0.1)              # p(sees a door | cell), ring of 5 cells


def test_4_3_1_corridor():
    bel = np.full(5, 0.2) * DOOR
    close(bel.sum(), 0.52, 1e-12)
    bel /= bel.sum()
    close(bel, (0.308, 0.308, 0.038, 0.308, 0.038), 5e-4)
    bel = np.roll(bel, 1) * DOOR
    close(bel.sum(), 0.369, 5e-4)
    bel /= bel.sum()
    close(bel, (1 / 12, 2 / 3, 1 / 12, 1 / 12, 1 / 12), 1e-12)
    bel = np.roll(bel, 1) * (1 - DOOR)
    close((bel.sum(), bel[2] / bel.sum()), (0.725, 0.83), 5e-3)


def test_4_3_2_motion_noise():
    rng = np.random.default_rng(0)
    p = c4.sample_motion(np.zeros((200_000, 3)), (0, 0, 0), (0, 0, 0.15), (0.2,) * 4, rng)
    close(p.std(axis=0), (0.067, 0, 0.067), 5e-4)
    close((math.degrees(0.067), math.sqrt(0.01), math.sqrt(0.1)), (3.8, 0.10, 0.32), 5e-2)


def test_4_3_3_two_ways_to_combine_rays():
    q = np.array([c4.CONFIG["z_hit"] * math.exp(-d * d / (2 * 0.2**2)) + c4.CONFIG["z_rand"] / 8 for d in (0, 0.1, 0.5)])
    close(q, (0.5625, 0.5037, 0.0845), 5e-5)
    rays = np.repeat(q[:, None], 60, axis=1)
    w = c4.likelihood(rays)
    close(w, (11.68, 8.67, 1.04), 5e-3)
    close(w / w.sum(), (0.55, 0.41, 0.05), 6e-3)
    w = c4.likelihood(rays, "prob")
    close(w / w.sum(), (0.999, 0.001, 0), 5e-4)
    close(math.exp(-0.5), 0.61, 5e-3)


def test_4_3_4_particles():
    close(10 * 2 * DOOR / 5.2, (3.08, 3.08, 0.38, 3.08, 0.38), 6e-3)
    lost, runs = 0, 20_000
    for seed in range(runs):
        rng, x = np.random.default_rng(seed), np.repeat(np.arange(5), 2)
        for step in range(2):
            x = (x + step) % 5
            x = rng.choice(x, size=10, p=DOOR[x] / DOOR[x].sum())
        lost += 1 not in x
    close(lost / runs, 0.028, 2e-3)
    assert c4.kld_limit(20, 0.05, 0.99, 1, 10**6) == 250
    assert c4.kld_limit(42, 0.05, 0.99, 500, 2000) == 500 < c4.kld_limit(43, 0.05, 0.99, 500, 2000)


def test_4_3_6_estimate():
    rng = np.random.default_rng(0)
    cloud = np.concatenate([np.full(600, 1.0), np.full(400, 5.0)])
    poses = np.column_stack([cloud, np.zeros(1000), np.zeros(1000)]) + rng.normal(0, 0.03, (1000, 3))
    close((poses[:, 0].mean(), c4.estimate(poses)[0]), (2.6, 1.0), 1e-2)
    a = np.radians([179, -179, 177])
    close(math.degrees(math.atan2(np.sin(a).sum(), np.cos(a).sum())), 179, 1e-9)
    close(np.mean([179, -179, 177]), 59, 1e-9)
    fix = c3.compose((3, 1, math.pi / 2), c3.invert((2, 1, 0)))
    close(fix, (4, -1, math.pi / 2), 1e-12)
    close(c3.compose(fix, (2.5, 1, 0))[:2], (3, 1.5), 1e-12)


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-q"]))
