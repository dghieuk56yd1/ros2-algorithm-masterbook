"""Metrics shared by the benchmark sections of docs/repos/ and docs/amr_research/. Requires numpy only.

    python3 docs/scripts/bench_metrics.py ate truth.tum estimate.tum      # also: rpe (1 m segments)
    python3 docs/scripts/bench_metrics.py step log.csv 0.2                # columns t, value; target 0.2
    python3 docs/scripts/bench_metrics.py jitter stamps.txt               # one time stamp (s) per line

TUM format: one line `t x y z qx qy qz qw` per pose. Planar robots use x, y and the yaw of the quaternion.
"""
import math
import sys

import numpy as np


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


# --8<-- [start:trajectory]
def sync(t_ref, ref, t_est, est):
    """Reference pose (x, y, yaw) interpolated at the stamps of the estimate; no nearest-neighbour matching."""
    keep = (t_est >= t_ref[0]) & (t_est <= t_ref[-1])
    t = t_est[keep]
    yaw = np.interp(t, t_ref, np.unwrap(ref[:, 2]))
    return t, np.column_stack([np.interp(t, t_ref, ref[:, 0]), np.interp(t, t_ref, ref[:, 1]), yaw]), est[keep]


def align(ref, est):
    """Rigid 2D transform (R, p) with the smallest sum |R est + p - ref|^2 (Umeyama without scale)."""
    a, b = ref[:, :2].mean(0), est[:, :2].mean(0)
    u, _, vt = np.linalg.svd((ref[:, :2] - a).T @ (est[:, :2] - b))
    rot = u @ np.diag([1.0, np.linalg.det(u @ vt)]) @ vt
    return rot, a - rot @ b


def ate(ref, est, aligned=False):
    """Absolute trajectory error: RMSE of the position (m). aligned=False: both start in the same frame."""
    p = est[:, :2]
    if aligned:
        rot, shift = align(ref, est)
        p = p @ rot.T + shift
    return float(np.sqrt(((p - ref[:, :2]) ** 2).sum(1).mean()))


def rpe(ref, est, length=1.0):
    """Relative pose error over segments of `length` metres: RMSE of position (m) and yaw (rad)."""
    s = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(ref[:, :2], axis=0).T))])
    ends = np.searchsorted(s, s + length)
    i = np.nonzero(ends < len(s))[0]
    j = ends[i]
    if not len(i):
        raise ValueError("path shorter than one segment")

    def local(p):
        d, c, n = p[j, :2] - p[i, :2], np.cos(p[i, 2]), np.sin(p[i, 2])
        return np.column_stack([c * d[:, 0] + n * d[:, 1], -n * d[:, 0] + c * d[:, 1]]), wrap(p[j, 2] - p[i, 2])

    (a, da), (b, db) = local(ref), local(est)
    return float(np.sqrt(((a - b) ** 2).sum(1).mean())), float(np.sqrt((wrap(da - db) ** 2).mean()))
# --8<-- [end:trajectory]


# --8<-- [start:step]
def step_metrics(t, y, target, start=0.0, band=0.05):
    """Step from `start` to `target` at t[0]: rise 10-90 % (s), overshoot (-), settling time (s), steady error."""
    z = (np.asarray(y, float) - start) / (target - start)
    t = np.asarray(t, float) - t[0]
    rise = t[np.argmax(z >= 0.9)] - t[np.argmax(z >= 0.1)] if z.max() >= 0.9 else math.nan
    out = np.nonzero(np.abs(z - 1) > band)[0]
    settle = 0.0 if not len(out) else (t[out[-1] + 1] if out[-1] + 1 < len(t) else math.nan)
    tail = z[-max(len(z) // 5, 1):]
    return {"rise": float(rise), "overshoot": float(max(z.max() - 1, 0.0)), "settle": float(settle),
            "steady_error": float((tail.mean() - 1) * (target - start))}


def jitter(stamps):
    """Rate (Hz), standard deviation and worst gap (s) of a list of stamps."""
    gap = np.diff(np.asarray(stamps, float))
    return {"hz": float(1 / gap.mean()), "std": float(gap.std()), "p99": float(np.percentile(gap, 99)),
            "max": float(gap.max()), "backwards": int((gap <= 0).sum())}


def success_interval(ok, n, z=1.96):
    """Wilson 95 % interval of a success rate: 9 of 10 does not mean 90 %."""
    p, k = ok / n, 1 + z * z / n
    mid, half = (p + z * z / (2 * n)) / k, z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / k
    return mid - half, mid + half
# --8<-- [end:step]


def read_tum(path):
    a = np.atleast_2d(np.loadtxt(path))
    x, y, z, w = a[:, 4:8].T
    return a[:, 0], np.column_stack([a[:, 1], a[:, 2], np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))])


def main(argv):
    if len(argv) < 2:
        sys.exit(__doc__)
    kind, files = argv[0], argv[1:]
    if kind in ("ate", "rpe"):
        _, ref, est = sync(*read_tum(files[0]), *read_tum(files[1]))
        if kind == "ate":
            print(f"ATE {ate(ref, est) * 1e3:.1f} mm, aligned {ate(ref, est, True) * 1e3:.1f} mm, {len(est)} poses")
        else:
            p, a = rpe(ref, est)
            print(f"RPE over 1 m: {p * 1e3:.1f} mm, {math.degrees(a):.2f} deg")
    elif kind == "step":
        a = np.loadtxt(files[0], delimiter=",", ndmin=2)
        print(step_metrics(a[:, 0], a[:, 1], float(files[1])))
    elif kind == "jitter":
        print(jitter(np.loadtxt(files[0])))
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main(sys.argv[1:])
