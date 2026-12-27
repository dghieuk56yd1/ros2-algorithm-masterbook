#!/usr/bin/env python3
"""Lesson 21.3: hand-eye calibration AX = XB with synthetic noisy data.

Run from the repo root to print every number used in the chapter (about 25 s):
    python3 docs/scripts/handeye_axxb.py
    python3 docs/scripts/handeye_axxb.py noise degenerate      # one section: small solve noise degenerate gain setups
Units are SI (m, rad). T_ab maps coordinates of frame b into frame a. Transforms are 4 x 4 arrays.
Eye-in-hand: b = base, g = gripper flange, c = camera, t = target; unknown X = T_gc.
Requires numpy.
"""
import math
import sys

import numpy as np


# --8<-- [start:so3]
def skew(w):
    return np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])


def rot_exp(w):
    """Rodrigues: rotation vector [rad] -> matrix."""
    a = np.linalg.norm(w)
    K = skew(w)
    if a < 1e-9:
        return np.eye(3) + K
    return np.eye(3) + math.sin(a) / a * K + (1 - math.cos(a)) / a ** 2 * K @ K


def rot_log(R):
    """Matrix -> rotation vector with angle in [0, pi]."""
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])     # 2 sin(a) * axis
    s, c = np.linalg.norm(v) / 2, (np.trace(R) - 1) / 2
    a = math.atan2(s, c)
    if s > 1e-6:
        return v * a / (2 * s)
    if c > 0:
        return v / 2
    S = (R + np.eye(3)) / 2                                     # angle near pi: axis from the largest column
    k = int(np.diag(S).argmax())
    return a * S[:, k] / np.linalg.norm(S[:, k])


def nearest_rotation(M):
    U, _, Vt = np.linalg.svd(M)
    return U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt


def make(R, t):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return T


def inv(T):
    return make(T[:3, :3].T, -T[:3, :3].T @ T[:3, 3])
# --8<-- [end:so3]


# --8<-- [start:pairs]
def motion_pairs(T_bg, T_ct, min_angle=0.0):
    """Relative motions between all pairs of stations, A X = X B. Pairs that turn less than min_angle are dropped."""
    pairs = []
    for i in range(len(T_bg)):
        for j in range(i + 1, len(T_bg)):
            A = inv(T_bg[j]) @ T_bg[i]                          # gripper frame i seen from gripper frame j
            B = T_ct[j] @ inv(T_ct[i])                          # camera frame i seen from camera frame j
            if np.linalg.norm(rot_log(A[:3, :3])) >= min_angle:
                pairs.append((A, B))
    return pairs


def solve_translation(R, pairs):
    """(R_A - I) t = R t_B - t_A, stacked over all pairs, least squares."""
    C = np.vstack([A[:3, :3] - np.eye(3) for A, _ in pairs])
    d = np.concatenate([R @ B[:3, 3] - A[:3, 3] for A, B in pairs])
    return np.linalg.lstsq(C, d, rcond=None)[0]
# --8<-- [end:pairs]


# --8<-- [start:tsai]
def tsai_lenz(pairs):
    """Tsai and Lenz, 1989. Rotation from modified Rodrigues vectors P = 2 sin(a/2) n, then translation."""
    def mod_rodrigues(R):
        w = rot_log(R)
        a = np.linalg.norm(w)
        return w * (2 * math.sin(a / 2) / a if a > 1e-9 else 1.0)

    S, d = [], []
    for A, B in pairs:
        Pa, Pb = mod_rodrigues(A[:3, :3]), mod_rodrigues(B[:3, :3])
        S.append(skew(Pa + Pb))
        d.append(Pb - Pa)
    p = np.linalg.lstsq(np.vstack(S), np.concatenate(d), rcond=None)[0]       # p = tan(theta/2) n
    P = 2 * p / math.sqrt(1 + p @ p)
    n2 = P @ P
    R = (1 - n2 / 2) * np.eye(3) + 0.5 * (np.outer(P, P) + math.sqrt(max(4 - n2, 0)) * skew(P))
    return make(R, solve_translation(R, pairs))
# --8<-- [end:tsai]


# --8<-- [start:park]
def park_martin(pairs):
    """Park and Martin, 1994. log A = R_X log B, solved in closed form by SVD, then translation."""
    M = sum(np.outer(rot_log(A[:3, :3]), rot_log(B[:3, :3])) for A, B in pairs)
    R = nearest_rotation(M)
    return make(R, solve_translation(R, pairs))
# --8<-- [end:park]


# --8<-- [start:refine]
def refine(T_bg, T_ct, X, sigma_rot, sigma_trans, iters=20):
    """Gauss-Newton on X = T_gc and Y = T_bt together: every station must place the target at the same Y."""
    Y = T_bg[0] @ X @ T_ct[0]

    def residual(X, Y):
        out = []
        for G, C in zip(T_bg, T_ct):
            E = inv(C) @ inv(X) @ inv(G) @ Y                    # identity when station, X and Y agree
            out += [rot_log(E[:3, :3]) / sigma_rot, E[:3, 3] / sigma_trans]
        return np.concatenate(out)

    def moved(T, d):
        return T @ make(rot_exp(d[:3]), d[3:])

    for _ in range(iters):
        r, h = residual(X, Y), 1e-6
        J = np.stack([(residual(moved(X, h * e[:6]), moved(Y, h * e[6:])) - r) / h for e in np.eye(12)], axis=1)
        step = np.linalg.lstsq(J, -r, rcond=1e-6)[0]            # a direction the data cannot see is left alone
        X, Y = moved(X, step[:6]), moved(Y, step[6:])
        if np.abs(step).max() < 1e-10:
            break
    cov = np.linalg.pinv(J.T @ J, rcond=1e-12)
    return X, Y, cov, float(r @ r) / max(len(r) - 12, 1)        # last: near 1 if the sigmas are right
# --8<-- [end:refine]


# --8<-- [start:excite]
def excitation(pairs):
    """How well the motions determine X. Both numbers near zero: degenerate.

    first : second singular value of the stacked rotation axes, sees parallel axes
    second: smallest singular value of the stacked (R_A - I), scales the error of the translation
    """
    w = np.array([rot_log(A[:3, :3]) for A, _ in pairs]) / math.sqrt(len(pairs))
    C = np.vstack([A[:3, :3] - np.eye(3) for A, _ in pairs]) / math.sqrt(len(pairs))
    return np.linalg.svd(w, compute_uv=False)[1], np.linalg.svd(C, compute_uv=False)[-1]
# --8<-- [end:excite]


# --8<-- [start:gain]
def noise_gain(theta, phi):
    """Noise of X divided by noise of one motion, for two motions that turn by theta about axes phi apart [rad].

    The same factor holds for the rotation and for the translation (with a known rotation)."""
    return math.sqrt(2 / math.sin(phi) ** 2 + 0.5) / (2 * math.sin(theta / 2))


def screw_mismatch(pairs):
    """A and B are the same screw seen from two frames: same angle, same slide along the axis, whatever X is.

    Returns (n, 2): difference of the angles [rad] and of the slides [m]. Large rows are bad stations."""
    out = []
    for A, B in pairs:
        a, b = rot_log(A[:3, :3]), rot_log(B[:3, :3])
        na, nb = np.linalg.norm(a), np.linalg.norm(b)
        out.append((na - nb, a @ A[:3, 3] / na - b @ B[:3, 3] / nb))
    return np.array(out)


def drop_bad_stations(T_bg, T_ct, sigma_rot, sigma_trans, limit=4.0):
    """Remove the station with the worst median screw mismatch until every station is below `limit` sigmas."""
    keep = list(range(len(T_bg)))
    while len(keep) > 4:
        score = []
        for i in keep:
            m = [screw_mismatch([(inv(T_bg[j]) @ T_bg[i], T_ct[j] @ inv(T_ct[i]))])[0] for j in keep if j != i]
            score.append(np.median(np.linalg.norm(np.array(m) / (math.sqrt(2) * np.array([sigma_rot, sigma_trans])), axis=1)))
        if max(score) < limit:
            break
        keep.pop(int(np.argmax(score)))
    return keep
# --8<-- [end:gain]


# --8<-- [start:synth]
X_TRUE = make(rot_exp(np.array([0.10, -0.15, math.pi / 2])), [-0.045, 0.012, 0.031])     # camera on the flange
Y_TRUE = make(rot_exp(np.array([math.pi, 0.0, 0.0])), [0.25, 0.02, 0.0])                 # board on the table


def stations(rng, n, spread=0.5, axis=None, distance=0.25):
    """Flange poses that look at the board from about `distance`, tilted by up to `spread` rad.

    axis given: only rotate about that axis of the camera (a planar arm or a lazy operator).
    """
    out = []
    for _ in range(n):
        tilt = rng.uniform(-spread, spread, 3) if axis is None else rng.uniform(-spread, spread) * np.asarray(axis)
        offset = np.append(rng.uniform(-0.03, 0.03, 2), distance + rng.uniform(-0.05, 0.05))
        T_ct = make(rot_exp(tilt), offset)
        out.append(Y_TRUE @ inv(T_ct) @ inv(X_TRUE))
    return out


def observe(rng, T_bg, sigma_rot, sigma_trans, sigma_arm=(0.0, 0.0)):
    """Camera poses of the board with noise, and flange poses as the arm reports them."""
    def noisy(T, sr, st):
        return T @ make(rot_exp(rng.normal(0, sr, 3) if sr else np.zeros(3)), rng.normal(0, st, 3) if st else np.zeros(3))
    T_ct = [noisy(inv(X_TRUE) @ inv(G) @ Y_TRUE, sigma_rot, sigma_trans) for G in T_bg]
    return [noisy(G, *sigma_arm) for G in T_bg], T_ct


def error(X, ref=X_TRUE):
    """(rotation error [deg], translation error [mm])"""
    return math.degrees(np.linalg.norm(rot_log(ref[:3, :3].T @ X[:3, :3]))), 1e3 * np.linalg.norm(X[:3, 3] - ref[:3, 3])
# --8<-- [end:synth]


METHODS = {"Tsai-Lenz": tsai_lenz, "Park-Martin": park_martin}
NOISE = (math.radians(0.3), 0.001)                              # camera pose noise per axis: 0.3 deg, 1 mm


def show_small():
    print("21.3 two motions by hand: X is a 90 deg turn about z and t = (0.05, 0, 0.03) m")
    X = make(rot_exp(np.array([0, 0, math.pi / 2])), [0.05, 0.0, 0.03])
    pairs = []
    for name, w, t in (("about x", [math.pi / 2, 0, 0], [0, 0, 0.1]), ("about y", [0, math.pi / 2, 0], [0.1, 0, 0])):
        A = make(rot_exp(np.array(w)), t)
        B = inv(X) @ A @ X
        pairs.append((A, B))
        print(f"  A {name}: log A = {np.degrees(rot_log(A[:3, :3])).round(3)} deg, log B = "
              f"{np.degrees(rot_log(B[:3, :3])).round(3)} deg, t_B = {B[:3, 3].round(4)}")
    for name, f in METHODS.items():
        Z = f(pairs)
        print(f"  {name:11s}: rotation vector {np.degrees(rot_log(Z[:3, :3])).round(4)} deg, t = {Z[:3, 3].round(5)}")
    M = sum(np.outer(rot_log(A[:3, :3]), rot_log(B[:3, :3])) for A, B in pairs) / (math.pi / 2) ** 2
    print(f"  Park-Martin M / (pi/2)^2 = {(M.round(6) + 0.0).tolist()}")
    C = np.vstack([A[:3, :3] - np.eye(3) for A, _ in pairs])
    d = np.concatenate([X[:3, :3] @ B[:3, 3] - A[:3, 3] for A, B in pairs])
    print(f"  rows of (R_A - I): {(C.round(6) + 0.0).tolist()}\n  right-hand side {(d.round(6) + 0.0).tolist()}")


def trial(seed, n, spread=0.5, axis=None, noise=NOISE, arm=(0.0, 0.0)):
    rng = np.random.default_rng(seed)
    G, C = observe(rng, stations(rng, n, spread, axis), *noise, arm)
    pairs = motion_pairs(G, C)
    out = {k: error(f(pairs)) for k, f in METHODS.items()}
    X, _, cov, chi2 = refine(G, C, park_martin(pairs), *noise)
    out["refined"] = error(X)
    return out, excitation(pairs), cov, chi2


def table(label, trials=40, **kw):
    runs = [trial(k, **kw) for k in range(trials)]
    med = {k: np.median([r[0][k] for r in runs], axis=0) for k in runs[0][0]}
    exc = np.median([r[1] for r in runs], axis=0)
    print(f"  {label:34s}" + "  ".join(f"{k} {v[0]:6.2f} deg {v[1]:7.2f} mm" for k, v in med.items()) +
          f"  axes {exc[0]:.3f}, translation {exc[1]:.3f}, chi2 {np.median([r[3] for r in runs]):.2f}")
    return med, runs


def show_solve():
    print("21.3 one data set: 12 stations, 0.3 deg and 1 mm of noise per axis")
    rng = np.random.default_rng(3)
    G, C = observe(rng, stations(rng, 12), *NOISE)
    pairs = motion_pairs(G, C)
    for name, f in METHODS.items():
        print("  %-11s: %.3f deg, %.2f mm" % (name, *error(f(pairs))))
    X, _, cov, chi2 = refine(G, C, park_martin(pairs), *NOISE)
    print("  refined    : %.3f deg, %.2f mm; predicted sigma %.3f deg, %.2f mm; chi2 per dof %.2f"
          % (*error(X), math.degrees(math.sqrt(np.trace(cov[:3, :3]))), 1e3 * math.sqrt(np.trace(cov[3:6, 3:6])), chi2))


def show_noise():
    print("21.3 median error of 40 trials, tilts up to 0.5 rad unless stated")
    for n in (3, 5, 10, 20):
        table(f"{n} stations", n=n, trials=40 if n < 20 else 20)
    for spread in (0.1, 0.25, 0.5, 0.8):
        table(f"10 stations, tilts up to {spread} rad", n=10, spread=spread)
    table("10 stations, arm 0.5 deg and 2 mm", n=10, arm=(math.radians(0.5), 0.002))
    big = (math.radians(1.0), 0.003)
    table("10 stations, camera 1 deg, 3 mm", n=10, noise=big)


def show_degenerate():
    print("21.3 degenerate motions, 10 stations, median of 40 trials")
    _, runs = table("rotations about one camera axis", n=10, axis=(1, 0, 0))
    table("pure translations (0.001 rad)", n=10, spread=0.001)
    G = stations(np.random.default_rng(0), 10, axis=(1, 0, 0))
    pairs = motion_pairs(*observe(np.random.default_rng(0), G, 0.0, 0.0))
    axis = X_TRUE[:3, :3] @ [1, 0, 0]                           # the common axis, in the gripper frame
    turned = rot_exp(0.3 * axis) @ X_TRUE[:3, :3]
    print(f"  one axis {axis.round(3)}, no noise: which wrong X still satisfies the equations?")
    for name, X in (("moved 20 mm along the axis", make(np.eye(3), 0.02 * axis) @ X_TRUE),
                    ("turned 0.3 rad about the axis", make(turned, solve_translation(turned, pairs)))):
        rot = max(np.abs(A[:3, :3] @ X[:3, :3] - X[:3, :3] @ B[:3, :3]).max() for A, B in pairs)
        pos = max(np.abs((A @ X - X @ B)[:3, 3]).max() for A, B in pairs)
        print(f"    {name:30s}: rotation equation off by {rot:.1e}, translation equation by {1e3 * pos:.1e} mm")


def show_gain(trials=400):
    print("21.3 two motions: noise of X / noise of one motion, formula and simulation (noise on B only)")
    sr, st = NOISE
    for theta, phi in ((10, 90), (30, 90), (60, 90), (90, 90), (60, 30), (60, 10)):
        th, ph, rot, pos = math.radians(theta), math.radians(phi), [], []
        for k in range(trials):
            rng, pairs, exact = np.random.default_rng(k), [], []
            for a in ([1.0, 0, 0], [math.cos(ph), math.sin(ph), 0]):
                A = make(rot_exp(th * np.array(a)), rng.uniform(-0.05, 0.05, 3))
                B = inv(X_TRUE) @ A @ X_TRUE
                pairs.append((A, B @ make(rot_exp(rng.normal(0, sr, 3)), np.zeros(3))))
                exact.append((A, make(B[:3, :3], B[:3, 3] + rng.normal(0, st, 3))))
            rot.append(rot_log(X_TRUE[:3, :3].T @ park_martin(pairs)[:3, :3]))
            pos.append(solve_translation(X_TRUE[:3, :3], exact) - X_TRUE[:3, 3])
        rms = [math.sqrt((np.array(v) ** 2).sum(1).mean()) for v in (rot, pos)]
        print(f"  turn {theta:3d} deg, axes {phi:2d} deg apart: formula {noise_gain(th, ph):5.2f}, "
              f"rotation {rms[0] / sr:5.2f}, translation {rms[1] / st:5.2f}")
    print("21.3 12 stations, in two of them the arm moved before the picture (5 deg, 10 mm)")
    raw, clean, found = [], [], 0
    for k in range(40):
        rng = np.random.default_rng(k)
        G, C = observe(rng, stations(rng, 12), *NOISE)
        for i in (2, 7):
            G[i] = G[i] @ make(rot_exp(math.radians(5) * _unit(rng)), 0.010 * _unit(rng))
        keep = drop_bad_stations(G, C, *NOISE)
        found += 2 not in keep and 7 not in keep
        raw.append(error(park_martin(motion_pairs(G, C))))
        clean.append(error(park_martin(motion_pairs([G[i] for i in keep], [C[i] for i in keep]))))
    print("  all stations: %.2f deg, %.1f mm" % tuple(np.median(raw, axis=0)) +
          "; after the screw test: %.2f deg, %.1f mm" % tuple(np.median(clean, axis=0)) + f"; both found in {found} of 40 runs")


def _unit(rng):
    v = rng.normal(size=3)
    return v / np.linalg.norm(v)


def show_setups():
    print("21.3 the same solver for both setups")
    rng = np.random.default_rng(5)
    T_bc = make(rot_exp(np.array([2.2, 0.3, -0.4])), [0.6, 0.1, 0.5])         # fixed camera, unknown
    T_gt = make(rot_exp(np.array([0.2, 0.1, 0.4])), [0.02, 0.0, 0.05])        # board held by the gripper
    G = [make(rot_exp(rng.uniform(-0.6, 0.6, 3)), rng.uniform(-0.1, 0.1, 3) + [0.3, 0, 0.3]) for _ in range(12)]
    C = [inv(T_bc) @ g @ T_gt for g in G]
    X = park_martin(motion_pairs([inv(g) for g in G], C))       # eye-to-hand: feed T_gb instead of T_bg
    print("  eye-to-hand, inverted arm poses   : %.1e deg, %.1e mm" % error(X, T_bc))
    X = park_martin(motion_pairs(G, C))
    print("  eye-to-hand, poses not inverted   : %.1f deg, %.0f mm" % error(X, T_bc))


SECTIONS = dict(small=show_small, solve=show_solve, noise=show_noise, degenerate=show_degenerate, gain=show_gain,
                setups=show_setups)

if __name__ == "__main__":
    for name in sys.argv[1:] or SECTIONS:
        SECTIONS[name]()
