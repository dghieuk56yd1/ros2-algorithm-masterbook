#!/usr/bin/env python3
"""Chapter 9: LDS-006 frames, scan assembly, scan time stamps and de-skew.

Run from the repo root to print every number used in the chapter:
    python3 docs/scripts/lidar_scan.py
Units are SI (m, rad, s) unless a name says otherwise (deg, mm). Requires numpy.
Frames: odom, base_footprint (B), laser_frame (L). A pose (x, y, theta) maps the child frame to the parent.
"""
import math

import numpy as np

# Parameters of repo A (robot_config.h, amr_lds006.h, amr_3wd.urdf.xacro).
N_BINS = 360                     # rays per revolution
RANGE_MIN, RANGE_MAX = 0.12, 8.0
BAUD, FRAME_SIZE, FRAMES_PER_REV = 115200, 22, 90
MOUNT = (0.128, 0.0, 0.0)        # laser_frame in base_footprint: x, y [m], yaw [rad]
SCAN_HZ = 4.8                    # sample log in buoi09_lidar.md
ODOM_HZ = 30


# --8<-- [start:parser]
HEADER, NO_RETURN = 0xFA, (0, 0x7777, 0x8888, 0x9999)


def index_valid(i):
    return 0xA0 <= i <= 0xF9 or i == 0xFB        # 0xFB: motor speed error, no usable points


def decode_frame(f):
    """22 bytes -> (index, speed, [(distance_mm, reflectivity)] * 4), or None if invalid."""
    if f[0] != HEADER or not index_valid(f[1]) or sum(f[:20]) & 0xFFFF != f[20] | f[21] << 8:
        return None
    w = [f[i] | f[i + 1] << 8 for i in range(2, 20, 2)]
    return f[1], w[0], list(zip(w[1::2], w[2::2]))


class Parser:
    """Byte-by-byte framing. A rejected frame only loses the bytes before the next possible header."""

    def __init__(self):
        self.buf, self.ok, self.bad = bytearray(), 0, 0

    def _resync(self):
        k = self.buf.find(HEADER, 1)
        del self.buf[:k if k > 0 else len(self.buf)]

    def push(self, byte):
        self.buf.append(byte)
        while self.buf and (self.buf[0] != HEADER or len(self.buf) > 1 and not index_valid(self.buf[1])):
            self._resync()
        if len(self.buf) < FRAME_SIZE:
            return None
        frame = decode_frame(self.buf)
        if frame:
            self.ok += 1
            self.buf.clear()
        else:
            self.bad += 1
            self._resync()
        return frame
# --8<-- [end:parser]


class FlushParser(Parser):
    """Naive variant for the comparison in section 9.1.2: drop the whole buffer when a frame is rejected."""

    def _resync(self):
        self.buf.clear()


# --8<-- [start:assemble]
def bin_index(deg, n=N_BINS, offset_deg=0.0, clockwise=False):
    """Sensor angle [deg] -> ray index of the published scan."""
    a = ((-deg if clockwise else deg) + offset_deg) % 360.0
    return math.floor(a * n / 360.0 + 0.5) % n


class Assembler:
    """Collect frames into one revolution. feed() returns (t_start, scan_time, ranges) at each wrap."""

    def __init__(self, n=N_BINS, offset_deg=0.0, clockwise=False):
        self.n, self.offset, self.cw = n, offset_deg, clockwise
        self.t_start = self.last = None
        self.ranges = np.full(n, np.inf)         # +inf: no return (REP 117)

    def feed(self, frame, t):
        index, _, points = frame
        if index == 0xFB:
            return None
        sector, scan = index - 0xA0, None
        if self.last is not None and sector < self.last:      # the head passed 0 deg
            if self.t_start is not None:                      # the first partial turn is dropped
                scan = self.t_start, t - self.t_start, self.ranges
            self.t_start, self.ranges = t, np.full(self.n, np.inf)
        self.last = sector
        for j, (mm, _) in enumerate(points):
            r = mm * 1e-3
            if mm not in NO_RETURN and RANGE_MIN <= r <= RANGE_MAX:
                i = bin_index(4 * sector + j, self.n, self.offset, self.cw)
                self.ranges[i] = min(self.ranges[i], r)       # keep the nearest obstacle
        return scan


def to_points(ranges):
    """LaserScan ranges -> (n, 2) points in laser_frame; rays without return become nan."""
    a = 2 * np.pi * np.arange(len(ranges)) / len(ranges)
    r = np.where(np.isfinite(ranges), ranges, np.nan)
    return np.column_stack([r * np.cos(a), r * np.sin(a)])
# --8<-- [end:assemble]


# --8<-- [start:stamp]
def clock_offset(t0, t1, t2, t3):
    """NTP offset (server - client) and its error bound.

    t0, t3: request sent / reply received (client clock); t1, t2: received / sent (server clock).
    """
    return ((t1 - t0) + (t2 - t3)) / 2, ((t3 - t0) - (t2 - t1)) / 2


def ray_phase(n=N_BINS, offset_deg=0.0, clockwise=False):
    """Fraction of the revolution at which each published ray was measured."""
    a = 360.0 * np.arange(n) / n - offset_deg
    return ((-a if clockwise else a) % 360.0) / 360.0


def scan_start(t_device, t_receive, scan_time, synced, latency=0.0):
    """Time of the first ray in ROS time, with or without a synchronised device clock."""
    return t_device if synced else t_receive - latency - scan_time
# --8<-- [end:stamp]


# --8<-- [start:deskew]
def compose(a, b):
    """Pose a * b; each is (x, y, theta), scalars or arrays."""
    c, s = np.cos(a[2]), np.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]


def invert(a):
    c, s = np.cos(a[2]), np.sin(a[2])
    return -c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]


def apply(a, p):
    """Transform points p (n, 2) by pose a; a may hold one pose per point."""
    c, s = np.cos(a[2]), np.sin(a[2])
    return np.column_stack([a[0] + c * p[:, 0] - s * p[:, 1], a[1] + s * p[:, 0] + c * p[:, 1]])


def twist_motion(v, w, dt):
    """Base motion over dt at constant twist (v, w): the exact arc of chapter 7."""
    half = np.asarray(w * dt) / 2
    chord = v * dt * np.sinc(half / np.pi)
    return chord * np.cos(half), chord * np.sin(half), 2 * half


def interpolate(t, times, poses):
    """Odometry pose at times t. poses: (m, 3) samples of /odom at `times`, which must cover t."""
    if np.min(t) < times[0] or np.max(t) > times[-1]:
        raise ValueError("odometry does not cover the scan")
    return (np.interp(t, times, poses[:, 0]), np.interp(t, times, poses[:, 1]),
            np.interp(t, times, np.unwrap(poses[:, 2])))


def deskew(points, t_rays, t_ref, pose_at, mount=MOUNT):
    """Points measured at t_rays, each in laser_frame at its own time -> laser_frame at t_ref."""
    laser_ref = compose(pose_at(t_ref), mount)
    laser_ray = compose(pose_at(t_rays), mount)
    return apply(compose(invert(laser_ref), laser_ray), points)


def to_ranges(points, n=N_BINS):
    """Points -> LaserScan ranges, nearest return per ray, +inf where no point falls."""
    p = points[np.isfinite(points[:, 0])]
    i = np.floor(np.arctan2(p[:, 1], p[:, 0]) * n / (2 * np.pi) + 0.5).astype(int) % n
    ranges = np.full(n, np.inf)
    np.minimum.at(ranges, i, np.hypot(p[:, 0], p[:, 1]))
    return ranges
# --8<-- [end:deskew]


# ---- Simulation used for the numbers in the chapter ----

def make_frame(index, speed, points):
    body = bytes([HEADER, index]) + speed.to_bytes(2, "little")
    body += b"".join(d.to_bytes(2, "little") + q.to_bytes(2, "little") for d, q in points)
    return body + (sum(body) & 0xFFFF).to_bytes(2, "little")


def make_stream(n_frames, seed=0):
    rng = np.random.default_rng(seed)
    return [make_frame(0xA0 + k % FRAMES_PER_REV, 28800,
                       [(int(d), int(q)) for d, q in zip(rng.integers(120, 8000, 4), rng.integers(0, 300, 4))])
            for k in range(n_frames)]


def corrupt(frames, p_flip, p_drop, seed=0):
    """Change each byte with probability p_flip, drop it with p_drop. Returns (stream, list of intact frames)."""
    rng = np.random.default_rng(seed)
    out, intact = bytearray(), []
    for f in frames:
        flip, drop = rng.random(FRAME_SIZE) < p_flip, rng.random(FRAME_SIZE) < p_drop
        if not (flip.any() or drop.any()):
            intact.append(decode_frame(f))
        for b, fl, dr in zip(f, flip, drop):
            if not dr:
                out.append(b ^ int(rng.integers(1, 256)) if fl else b)
    return bytes(out), intact


def parse(parser, stream):
    return [f for f in map(parser.push, stream) if f]


# A 6 m x 4 m room with a 0.5 m x 0.4 m box, in odom [m]: wall segments (x0, y0, x1, y1).
def _box(x0, y0, x1, y1):
    return [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]


ROOM = np.array(_box(-2.5, -1.8, 3.5, 2.2) + _box(1.6, -1.2, 2.1, -0.8))


def raycast(x, y, a):
    """Distance along each ray (x, y, a) to the nearest wall of ROOM."""
    x, y, dx, dy = (np.asarray(q)[:, None] for q in (x, y, np.cos(a), np.sin(a)))
    ex, ey = ROOM[:, 2] - ROOM[:, 0], ROOM[:, 3] - ROOM[:, 1]
    den = dx * ey - dy * ex
    with np.errstate(divide="ignore", invalid="ignore"):
        t = ((ROOM[:, 0] - x) * ey - (ROOM[:, 1] - y) * ex) / den
        u = ((ROOM[:, 0] - x) * dy - (ROOM[:, 1] - y) * dx) / den
    return np.where((np.abs(den) > 1e-12) & (t > 0) & (u >= 0) & (u <= 1), t, np.inf).min(axis=1)


def true_scan(pose_at, t_s, scan_time, phase=None):
    """Simulate one revolution from a moving base. Returns (ray times, laser poses, points in laser_frame)."""
    phase = ray_phase() if phase is None else phase
    t = t_s + phase * scan_time
    laser = compose(pose_at(t), MOUNT)
    a = 2 * np.pi * np.arange(len(phase)) / len(phase)
    r = raycast(laser[0], laser[1], laser[2] + a)
    return t, laser, np.column_stack([r * np.cos(a), r * np.sin(a)])


def endpoint_error(points, pose, laser, raw):
    """Error [m] of points placed in odom with one base pose, against the true hit points."""
    return np.hypot(*(apply(compose(pose, MOUNT), points) - apply(laser, raw)).T)


def rotation_bias(points, pose, laser, raw):
    """Rotation [rad] of the best rigid fit of the true hit points onto the placed scan (2D Kabsch)."""
    a, b = apply(laser, raw), apply(compose(pose, MOUNT), points)
    a, b = a - a.mean(0), b - b.mean(0)
    return math.atan2(np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]), np.sum(a * b))


def scenario(v, w, scan_time=1 / SCAN_HZ, latency=0.01, v_acc=0.0, w_acc=0.0):
    """Errors of each way to place one scan. Base starts at the origin of odom at t = 0."""
    fine = np.linspace(-0.1, scan_time + 0.1, 40001)       # reference path by fine integration
    dt = fine[1] - fine[0]
    vt, wt = v + v_acc * fine, w + w_acc * fine
    th = np.concatenate([[0], np.cumsum((wt[1:] + wt[:-1]) / 2 * dt)])
    vx, vy = vt * np.cos(th), vt * np.sin(th)
    path = np.column_stack([np.concatenate([[0], np.cumsum((q[1:] + q[:-1]) / 2 * dt)]) for q in (vx, vy)] + [th])
    path[:, :2] -= [np.interp(0, fine, path[:, 0]), np.interp(0, fine, path[:, 1])]
    truth = lambda t: interpolate(t, fine, path)           # noqa: E731
    t, laser, raw = true_scan(truth, 0.0, scan_time)

    times = np.arange(-0.05, scan_time + 0.05 + 1 / ODOM_HZ, 1 / ODOM_HZ)
    times = times[times <= fine[-1]]
    poses = np.column_stack(truth(times))
    odom = lambda q: interpolate(q, times, poses)          # noqa: E731
    mid = scan_time / 2

    def result(points, t_ref, pose=truth):
        e = endpoint_error(points, pose(t_ref), laser, raw)
        return math.sqrt(np.mean(e**2)), e.max(), rotation_bias(points, pose(t_ref), laser, raw)

    twist = lambda q: twist_motion(v + v_acc * mid, w + w_acc * mid, np.asarray(q) - mid)    # noqa: E731
    scaled = poses.copy()
    scaled[:, 2] = scaled[:, 2] * 1.05
    return {
        "raw, stamp = start": result(raw, 0.0),
        "raw, stamp = middle": result(raw, mid),
        "raw, stamp = receive": result(raw, scan_time + latency),
        "de-skew, /odom 30 Hz": result(deskew(raw, t, mid, odom), mid),
        "de-skew, constant twist": result(deskew(raw, t, mid, twist), mid),
        "de-skew, yaw rate +5 %": result(deskew(raw, t, mid, lambda q: interpolate(q, times, scaled)), mid),
        "de-skew, reversed order": result(deskew(raw, scan_time - t, mid, odom), mid),
    }


def main():
    print("3.2 framing")
    f = make_frame(0xA2, 22600, [(1000, 300), (0x7777, 0), (2500, 45), (150, 1)])
    print(f"  frame {f.hex(' ')}")
    print(f"  checksum 0x{f[20] | f[21] << 8:04X}, decoded {decode_frame(f)}")
    bits = FRAMES_PER_REV * FRAME_SIZE * 10
    print(f"  UART load at {SCAN_HZ} Hz: {bits * SCAN_HZ:.0f} bit/s = {bits * SCAN_HZ / BAUD:.1%} of {BAUD}; "
          f"5 Hz: {bits * 5 / BAUD:.1%}; hard limit {BAUD / bits:.2f} Hz")
    print(f"  one frame on the wire: {FRAME_SIZE * 10 / BAUD * 1e3:.2f} ms; "
          f"frame period {1e3 / SCAN_HZ / FRAMES_PER_REV:.2f} ms")
    print(f"  2048-byte RX buffer holds {2048 * 10 / (bits * SCAN_HZ) * 1e3:.0f} ms of data")
    old_new = np.convolve(np.ones(256), np.ones(256)) / 65536
    print(f"  two random bytes keep their sum: {np.sum(old_new**2):.2%}")
    frames = make_stream(20000)
    for flip, drop in ((1e-3, 0), (0, 1e-3), (1e-2, 1e-3)):
        stream, intact = corrupt(frames, flip, drop, seed=1)
        key = {repr(f) for f in intact}
        got = [[repr(f) in key for f in parse(p, stream)] for p in (Parser(), FlushParser())]
        print(f"  flip {flip:g} drop {drop:g}: intact {len(intact)}; " + "; ".join(
            f"{name} {sum(g)} ({sum(g) / len(intact):.2%}), wrong frames accepted {len(g) - sum(g)}"
            for name, g in zip(("resync", "flush"), got)))

    print("3.3 scan assembly")
    d = 2 * math.pi / N_BINS
    print("  ray spacing [mm]: " + ", ".join(f"{r} m: {r * d * 1e3:.0f}" for r in (1, 3, 5, 8)))
    print(f"  spacing reaches the 5 cm map cell at {0.05 / d:.2f} m")
    print(f"  bins: 90 deg -> {bin_index(90)}; offset 2.5 -> {bin_index(0, offset_deg=2.5)}; "
          f"clockwise 90 -> {bin_index(90, clockwise=True)}")
    for n in (240, 360, 720):
        used = {bin_index(k, n) for k in range(360)}
        print(f"  N = {n}: 360 samples fill {len(used)} of {n} rays")
    p = apply(MOUNT, np.array([[2.0 * math.cos(math.radians(30)), 2.0 * math.sin(math.radians(30))]]))[0]
    print(f"  ray 30, r = 2 m -> base ({p[0]:.4f}, {p[1]:.4f}) m")

    print("3.4 stamps")
    T = 1 / SCAN_HZ
    off, bound = clock_offset(10.000, 510.006, 510.007, 10.011)
    print(f"  clock offset {off:.4f} s +- {bound * 1e3:.1f} ms; drift at 40 ppm over 10 s: {40e-6 * 10 * 1e3:.1f} ms")
    lag = [3 / 360 * T, FRAME_SIZE * 10 / BAUD, 1e-3]
    print("  start stamp lags ray 0 by " + " + ".join(f"{x * 1e3:.2f}" for x in lag)
          + f" = {sum(lag) * 1e3:.1f} ms -> {math.degrees(0.4 * sum(lag)):.2f} deg at 0.4 rad/s")
    print(f"  scan period {T * 1e3:.1f} ms, time_increment {T / N_BINS * 1e3:.4f} ms")
    print(f"  first-ray stamp, clock synced {scan_start(100.0, 100.218, T, True):.4f}, "
          f"not synced {scan_start(100.0, 100.218, T, False, 0.01):.4f} (receive 100.2180)")
    for name, w in (("Nav2 0.4 rad/s", 0.4), ("firmware 3.0 rad/s", 3.0)):
        print(f"  {name}: w*T = {math.degrees(w * T):.2f} deg; start-stamp yaw bias {math.degrees(w * T / 2):.2f} deg; "
              f"rms factor start {w * T / math.sqrt(3) * 1e3:.1f} mm/m, middle {w * T / math.sqrt(12) * 1e3:.1f} mm/m")
    print(f"  jump when the stamp source changes: {(T + 0.01) * 1e3:.0f} ms = "
          f"{math.degrees(0.4 * (T + 0.01)):.2f} deg at 0.4 rad/s")
    print(f"  max_stamp_skew = 1 s accepts a device clock from {1 - T - 0.01:.2f} s slow to {1 + T + 0.01:.2f} s fast; "
          f"{math.degrees(0.4 * (1 - T - 0.01)):.0f} deg at 0.4 rad/s")
    ph = ray_phase(offset_deg=90.0)
    print(f"  offset 90 deg: ray 89 at {ph[89] * T * 1e3:.1f} ms, ray 90 at {ph[90] * T * 1e3:.1f} ms; "
          f"clockwise: ray 1 at {ray_phase(clockwise=True)[1] * T * 1e3:.1f} ms")

    print("3.5 de-skew")
    v, w, r, a = 0.2, 0.4, 3.0, math.radians(90)
    dt = T / 4 - T / 2
    pt = np.array([[r * math.cos(a), r * math.sin(a)]])
    motion = lambda q: twist_motion(v, w, np.atleast_1d(q))                                  # noqa: E731
    fixed = deskew(pt, np.array([T / 4]), T / 2, motion)[0]
    first = dt * np.array([v - w * pt[0, 1], w * (MOUNT[0] + pt[0, 0])])
    print(f"  one ray: dt = {dt * 1e3:.2f} ms, exact ({fixed[0]:.4f}, {fixed[1]:.4f}), "
          f"shift ({(fixed[0] - pt[0, 0]) * 1e3:.2f}, {(fixed[1] - pt[0, 1]) * 1e3:.2f}) mm, "
          f"first order ({first[0] * 1e3:.2f}, {first[1] * 1e3:.2f}) mm")
    for label, kw in (("v=0.20 w=0", dict(v=0.2, w=0.0)), ("v=0 w=0.4", dict(v=0.0, w=0.4)),
                      ("v=0.30 w=0.4", dict(v=0.3, w=0.4)), ("v=0.40 w=3.0", dict(v=0.4, w=3.0)),
                      ("v 0->, 0.8 m/s2; w 0->, 2 rad/s2", dict(v=0.0, w=0.0, v_acc=0.8, w_acc=2.0))):
        print(f"  {label}")
        for name, (rms, peak, yaw) in scenario(**kw).items():
            print(f"    {name:26s} rms {rms * 1e3:7.2f} mm  max {peak * 1e3:7.2f} mm  yaw {math.degrees(yaw):+7.3f} deg")
    print(f"  heading error at 2 rad/s2: 30 Hz interpolation {2 / ODOM_HZ**2 / 8 * 1e3:.2f} mrad, "
          f"constant twist {2 * (T / 2)**2 / 2 * 1e3:.1f} mrad")
    for w in (0.4, -0.4, 3.0):
        t, laser, raw = true_scan(lambda q: twist_motion(0.0, w, np.asarray(q)), 0.0, T)
        out = to_ranges(deskew(raw, t, T / 2, lambda q: twist_motion(0.0, w, np.asarray(q))))
        print(f"  w={w:+.1f}: {np.isinf(out).sum()} empty rays after re-binning, "
              f"angle stretch {w * T / (2 * math.pi):+.2%}, seam {math.degrees(w * T):+.2f} deg")
    move = lambda q: twist_motion(0.3, 0.4, np.asarray(q))                                   # noqa: E731
    t, _, raw = true_scan(move, 0.0, T)
    ideal = np.hypot(*true_scan(lambda q: move(np.full_like(q, T / 2)), 0.0, T)[2].T)        # base frozen at T/2
    out = to_ranges(deskew(raw, t, T / 2, move))
    for name, r in (("raw", np.hypot(*raw.T)), ("de-skewed", out)):
        e = np.abs(r - ideal)[np.isfinite(r)] * 1e3
        print(f"  v=0.30 w=0.4, range error per ray, {name}: median {np.median(e):.1f} mm, "
              f"90th percentile {np.percentile(e, 90):.1f} mm")
    print(f"  re-binning rounds the angle: rms {2 * math.pi / N_BINS / math.sqrt(12) * 1e3:.1f} mm/m, "
          f"max {math.pi / N_BINS * 1e3:.1f} mm/m")


if __name__ == "__main__":
    main()
