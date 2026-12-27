#!/usr/bin/env python3
"""A PROPOSED Mecanum version of repo A: kinematics, faults, odometry, control and MuJoCo checks.

    python3 docs/scripts/mecanum_lab.py                  # every table of docs/amr_research/02 (about 1 min)
    python3 docs/scripts/mecanum_lab.py kin scale        # parts: kin layout fault scale load floor odom ekf track energy mujoco truth

Wheel order everywhere: FL, FR, RL, RR. Body frame: x forward, y left (REP-103), origin at the wheel centre.
The plant is a planar rigid body with Coulomb friction along the roller axes. Nothing was measured on a real robot.
SI units. Requires numpy; the parts `mujoco` and `truth` also need `pip install mujoco`.
"""
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from amr_upgrades_lab import TreadMpc, move  # noqa: E402
from bench_metrics import ate, rpe  # noqa: E402

R, LX, LY = 0.05, 0.10, 0.1115            # 100 mm wheels, wheelbase 0.20 m, track of repo A (robot_config.h:4) [m]
K = LX + LY
MASS, MU, MU_ROLL, G = 3.5, 0.6, 0.06, 9.81   # assumed: rubber on tile, bearing and deformation loss of the rollers
W_MAX = 10.0                              # wheel speed of the motor model of chapter 8 [rad/s]
TICK = 2 * math.pi * R / 800              # 800 counts per wheel turn (robot_config.h of repo A) [m]
POS = np.array([(LX, LY), (LX, -LY), (-LX, LY), (-LX, -LY)])
C = math.sqrt(0.5)
AXIS = C * np.array([(1, -1), (1, 1), (1, 1), (1, -1)])       # roller axis at the floor: traction acts along it
FREE = C * np.array([(1, 1), (-1, 1), (-1, 1), (1, 1)])       # across the axis: the roller turns
NAMES = ("FL", "FR", "RL", "RR")


# --8<-- [start:kin]
def jacobian(r=R, k=K):
    """J (4x3): wheel rates (rad/s) = J @ [vx, vy, omega]."""
    return np.array([[1, -1, -k], [1, 1, k], [1, 1, -k], [1, -1, k]]) / r


def pseudo_inverse(r=R, k=K):
    """J+ (3x4) = (J^T J)^-1 J^T in closed form: body twist from the four wheel rates."""
    return r / 4 * np.array([[1, 1, 1, 1], [-1, 1, 1, -1], [-1 / k, 1 / k, -1 / k, 1 / k]])


NULL = np.array([1, 1, -1, -1]) / 2       # unit vector with NULL @ J = 0


def null_residual(rates):
    """e_null (rad/s): zero whenever the four rates belong to one rigid-body motion."""
    return float(NULL @ rates)


def recover_twist_3wheel(rates, bad, r=R, k=K):
    """Body twist from the three wheels other than `bad`: rebuild its rate from the null-space constraint."""
    w = np.array(rates, float)
    w[bad] = 0.0
    w[bad] = -NULL @ w / NULL[bad]
    return pseudo_inverse(r, k) @ w
# --8<-- [end:kin]


# --8<-- [start:diagnose]
def diagnose(rates, gyro, null_tol=0.4, r=R, k=K):
    """Read the null residual together with a bias-free gyro rate (rad/s). Returns (verdict, suspect wheels).

    One wheel whose count is wrong by d gives e_null = +-d/2 and a yaw error of exactly r / (2 k) |e_null|.
    """
    e_null, e_yaw = null_residual(rates), float((pseudo_inverse(r, k) @ rates)[2] - gyro)
    one_wheel = r / (2 * k) * abs(e_null)
    if abs(e_null) < null_tol:
        return ("body turns differently" if abs(e_yaw) > r / (2 * k) * null_tol else "consistent"), ()
    if abs(e_yaw) < 0.5 * one_wheel:
        return "wheels fight, least squares holds", ()
    return "one wheel is wrong", ((1, 2) if e_null * e_yaw > 0 else (0, 3))


def robust_twist(rates, gyro, previous):
    """Body twist from the wheels with one bad wheel removed when the gyro says so. previous: last (vx, vy)."""
    _, pair = diagnose(rates, gyro)
    if not pair:
        return J_PLUS @ rates
    options = [recover_twist_3wheel(rates, j) for j in pair]          # the pair pushes the estimate opposite ways
    return min(options, key=lambda t: np.hypot(*(t[:2] - previous)))
# --8<-- [end:diagnose]


J, J_PLUS = jacobian(), pseudo_inverse()


# --8<-- [start:scale]
def scale_twist(twist, w_max=W_MAX):
    """Direction-preserving scaling: the largest s <= 1 with every wheel of J (s twist) inside +-w_max."""
    peak = np.abs(J @ twist).max()                        # = (|vx| + |vy| + k |omega|) / r
    return np.asarray(twist) * min(1.0, w_max / max(peak, 1e-9))


def scale_keep_yaw(twist, w_max=W_MAX):
    """Keep omega, shrink only the translation: for tasks where heading matters more than speed."""
    vx, vy, w = twist
    w = max(-w_max * R / K, min(w_max * R / K, w))
    s = min(1.0, (w_max * R - K * abs(w)) / max(abs(vx) + abs(vy), 1e-9))
    return np.array([s * vx, s * vy, w])


def clamp_wheels(twist, w_max=W_MAX):
    """The naive way: clip each wheel on its own. Returns wheel rates that no rigid motion can satisfy."""
    return np.clip(J @ twist, -w_max, w_max)
# --8<-- [end:scale]


# --8<-- [start:contact]
def friction_twist(rates, loads, iterations=4000, eps=1e-7):
    """Steady twist for wheel rates that may contradict each other: the one that wastes the least friction power.

    Minimises sum N_i |slip_i| (slip along the roller axis) by iteratively reweighted least squares.
    """
    A, b, N = C * R * J, C * R * np.asarray(rates, float), np.maximum(loads, 1e-9)
    t = J_PLUS @ rates
    for _ in range(iterations):
        q = N / np.sqrt((A @ t - b) ** 2 + eps ** 2)
        new = np.linalg.solve(A.T @ (q[:, None] * A), A.T @ (q * b))
        if np.abs(new - t).max() < 1e-10:
            break
        t = new
    return t
# --8<-- [end:contact]


def static_loads(cx=0.0, cy=0.0, warp=0.0):
    """Normal force of each wheel (N) with the centre of mass at (cx, cy); warp > 0 loads the FL-RR diagonal."""
    sx, sy = np.sign(POS).T
    n = MASS * G / 4 * (1 + sx * cx / LX + sy * cy / LY)
    lim = min(n[1], n[2]) if warp > 0 else min(n[0], n[3])
    return n + max(-lim, min(lim, warp)) * np.array([1, -1, -1, 1])


# --8<-- [start:plant]
class MecanumPlant:
    """Planar rigid body on four Mecanum wheels, each driven by a DC motor with its own PI speed loop."""

    def __init__(self, cx=0.0, cy=0.0, rough=0.0, dt=0.002, seed=0, v_s=0.06):
        self.dt, self.cx, self.cy, self.rough, self.v_s = dt, cx, cy, rough, v_s
        self.wheels = np.hstack([POS, AXIS, FREE, static_loads(cx, cy)[:, None]]).tolist()
        self.inertia = MASS * (0.30 ** 2 + 0.28 ** 2) / 12
        self.pose, self.v = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]           # base_link in odom, body twist
        self.w, self.integ, self.duty = [0.0] * 4, [0.0] * 4, [0.0] * 4
        self.angle, self.work, self.slip = [0.0] * 4, 0.0, [0.0] * 4
        rng = np.random.default_rng(1000 + seed)
        self.waves = [(rng.uniform(4, 14) * math.cos(a), rng.uniform(4, 14) * math.sin(a), rng.uniform(0, 6.3))
                      for a in rng.uniform(0, math.pi, 6)]             # floor height as a sum of waves

    def warp(self):
        """Load moved between the diagonals by an uneven floor (N), a smooth function of position."""
        x, y, _ = self.pose
        return self.rough * sum(math.sin(a * x + b * y + c) for a, b, c in self.waves) / math.sqrt(3)

    def control(self, target, measured, ts=0.02, ki=8.0, kp=0.6):
        """PI on wheel speed with feedforward; duty in [-1, 1], anti-windup by freezing."""
        for i in range(4):
            e = target[i] - measured[i]
            u = (target[i] + kp * e + self.integ[i] + ki * ts * e) / W_MAX
            if abs(u) < 1:
                self.integ[i] += ki * ts * e
            self.duty[i] = max(-1.0, min(1.0, u))

    def step(self, jam=None, push=(0.0, 0.0, 0.0), stall=1.2, lag=0.08):
        """One dt. jam: {wheel: extra load torque in N m}; push: external force and moment at base_link."""
        vx, vy, om = self.v
        fx, fy, mz = push
        i_eff, warp = stall * lag / W_MAX, self.warp() if self.rough else 0.0
        a, b, c, d = (q[6] for q in self.wheels)
        warp = max(-min(a, d), min(min(b, c), warp))                    # a wheel cannot pull on the floor
        for i, (x, y, ax, ay, bx, by, load0) in enumerate(self.wheels):
            n = load0 + (warp if i in (0, 3) else -warp)
            sx, sy = vx - om * y - R * self.w[i], vy + om * x           # slip of the wheel surface on the floor
            sa, sb = sx * ax + sy * ay, sx * bx + sy * by
            fa = -MU * n * sa / math.sqrt(sa * sa + self.v_s ** 2)   # traction, along the roller axis
            fb = -MU_ROLL * n * sb / math.sqrt(sb * sb + 1e-4)       # rolling loss of the roller
            gx, gy = fa * ax + fb * bx, fa * ay + fb * by
            fx, fy, mz = fx + gx, fy + gy, mz + x * gy - y * gx
            load = R * gx
            if jam and i in jam:
                load += jam[i] * max(-1.0, min(1.0, self.w[i] / 0.2))
            torque = stall * (self.duty[i] - self.w[i] / W_MAX)
            self.w[i] += self.dt * (torque - load) / i_eff
            self.angle[i] += self.dt * self.w[i]
            self.work += self.dt * max(0.0, torque * self.w[i])
            self.slip[i] = sa
        mz -= self.cx * fy - self.cy * fx                               # moment about the centre of mass
        dom = mz / self.inertia
        ucx, ucy = vx - om * self.cy, vy + om * self.cx                 # velocity of the centre of mass
        ucx += self.dt * (fx / MASS + om * ucy)
        ucy += self.dt * (fy / MASS - om * (vx - om * self.cy))
        om += self.dt * dom
        self.v = [ucx + om * self.cy, ucy - om * self.cx, om]
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        self.pose[0] += self.dt * (c * self.v[0] - s * self.v[1])
        self.pose[1] += self.dt * (s * self.v[0] + c * self.v[1])
        self.pose[2] += self.dt * om
# --8<-- [end:plant]


ACC_BIAS, ACC_SIGMA = (0.15, -0.10), 0.3  # assumed: under 1 deg of tilt, vibration per 20 ms mean [m/s^2]


def drive(profile, seed=0, events=(), dt=0.02, **plant):
    """Run a list of twists. events: (start, end, dict) with keys jam, snag, ticks (wheel, kept fraction)
    and open_loop (firmware that notices a dead encoder and drives that wheel on feedforward)."""
    rng = np.random.default_rng(seed)
    p = MecanumPlant(seed=seed, **plant)
    n_sub, last, shown = round(dt / p.dt), np.zeros(4), np.zeros(4)
    counted, before = np.zeros(4), np.zeros(4)
    out = {k: [] for k in ("truth", "enc", "gyro", "acc", "null", "duty", "slip", "twist")}
    out["truth"].append(tuple(p.pose))
    for k, twist in enumerate(profile):
        ev = {}
        for a, b, e in events:
            if a <= k * dt < b:
                ev = e
        target = J @ twist
        if ev.get("open_loop"):
            shown[ev["ticks"][0]] = target[ev["ticks"][0]]
        p.control(target.tolist(), shown.tolist())
        v0, yaw0, cx, cy = tuple(p.v), p.pose[2], 0.0, 0.0
        for _ in range(n_sub):
            push = (0.0, 0.0, 0.0)
            if ev.get("snag"):                             # an obstacle holds the body, the wheels keep turning
                push = (-150 * p.v[0], -150 * p.v[1], -3 * p.v[2])
            p.step(ev.get("jam"), push)
            cx, cy = cx + p.v[2] * p.v[1] / n_sub, cy + p.v[2] * p.v[0] / n_sub
        turned = R * (np.array(p.angle) - before)          # surface travel in this period
        before = np.array(p.angle)
        if "ticks" in ev:
            turned[ev["ticks"][0]] *= ev["ticks"][1]
        counted += turned
        ticks = np.floor(counted / TICK)
        shown = (ticks - last) * TICK / dt / R             # a fresh array each period
        last = ticks
        out["enc"].append(shown.copy())
        out["null"].append(null_residual(shown))
        out["gyro"].append((p.pose[2] - yaw0) / dt + rng.normal(0, 0.003))
        out["acc"].append(((p.v[0] - v0[0]) / dt - cx + ACC_BIAS[0] + rng.normal(0, ACC_SIGMA),
                           (p.v[1] - v0[1]) / dt + cy + ACC_BIAS[1] + rng.normal(0, ACC_SIGMA)))
        out["duty"].append(tuple(p.duty))
        out["slip"].append(tuple(p.slip))
        out["twist"].append(tuple(p.v))
        out["truth"].append(tuple(p.pose))
    out = {k: np.array(v) for k, v in out.items()}
    return dict(out, dt=dt, work=p.work)


def hold(twist, seconds, dt=0.02):
    return [np.asarray(twist, float)] * round(seconds / dt)


def pmap(f, jobs):
    with ProcessPoolExecutor(4) as pool:
        return list(pool.map(f, jobs))


def show_kin():
    assert np.allclose(J_PLUS, np.linalg.pinv(J)) and np.allclose(NULL @ J, 0)
    print("JJ+ diagonal (share of its own error a wheel keeps):", np.diag(J @ J_PLUS))
    for t in ((0.3, 0, 0), (0, 0.3, 0), (0.2, 0.2, 0), (0, 0, 1.0), (0.2, 0.1, 0.5)):
        w = J @ t
        print(f"  twist {t} -> wheels {np.round(w, 3)} rad/s -> back {np.round(J_PLUS @ w, 6)}")
    w = J @ (0.2, 0.1, 0.5) + np.array([0, 0, 1.0, 0])      # rear left counts 1 rad/s too much
    print(f"  RL +1 rad/s: e_null {null_residual(w):+.3f}, least squares {np.round(J_PLUS @ w, 4)}, "
          f"three wheels {np.round(recover_twist_3wheel(w, 2), 4)}")
    print("  blind directions (columns of J): e_null =", [round(null_residual(J[:, i]), 12) for i in range(3)])
    rng = np.random.default_rng(0)
    noise = rng.normal(0, 0.1, (20000, 4))
    four = noise @ J_PLUS.T
    three = np.array([recover_twist_3wheel(w, 2) for w in noise[:5000]])
    print("  twist noise for 0.1 rad/s per wheel, 4 wheels:", np.round(four.std(0), 5), " 3 wheels:", np.round(three.std(0), 5),
          " ratio^2:", np.round(three.var(0) / four.var(0), 2))


def show_layout():
    """Yaw moment per newton of traction for the two ways of mounting the same four wheels."""
    for name, axes in (("X seen from above (diamond on the floor)", AXIS), ("O seen from above (X on the floor)", FREE)):
        for lx, ly in ((LX, LY), (0.11, 0.11), (0.20, 0.11)):
            pos = np.sign(POS) * (lx, ly)
            arm = pos[:, 0] * axes[:, 1] - pos[:, 1] * axes[:, 0]
            print(f"  {name}: lx {lx} ly {ly}: lever arms {np.round(1e3 * arm, 1)} mm, "
                  f"largest yaw moment at mu N {MU * MASS * G / 4 * np.abs(arm).sum():.3f} N m, "
                  f"wheel speed for 1 rad/s {abs(arm[0]) / C / R:.3f} rad/s")


FAULTS = {"jammed wheel (0.95 N m)": dict(jam={2: 0.95}), "encoder keeps half its counts": dict(ticks=(2, 0.5)),
          "dead encoder, PI keeps pushing": dict(ticks=(2, 0.0)),
          "dead encoder, open-loop fallback": dict(ticks=(2, 0.0), open_loop=True), "body held, wheels spin": dict(snag=True)}


def show_fault():
    """What the null residual sees, and what it does not. Fault from 2 s to 5 s at the rear left wheel."""
    for motion, t in (("forward", (0.25, 0, 0)), ("strafe", (0, 0.2, 0))):
        for name, ev in FAULTS.items():
            d = drive(hold(t, 5.0), 0, [(2.0, 5.0, ev)], cx=0.01)
            m = slice(170, 250)
            est = d["enc"][m] @ J_PLUS.T
            three = np.array([recover_twist_3wheel(w, 2) for w in d["enc"][m]]).mean(0)
            print(f"  {motion:8s}{name:33s} e_null {d['null'][m].mean():+6.2f} (peak {np.abs(d['null'][100:]).max():5.2f}) rad/s | "
                  f"true {np.round(d['twist'][m].mean(0), 3)} | 4 wheels {np.round(est.mean(0), 3)} | 3 wheels {np.round(three, 3)} | "
                  f"duty {np.round(d['duty'][m].mean(0), 2)}")
    w = J @ (0.25, 0, 0)
    w[2] -= 3.0
    print("  friction decides who slips, wheel RL 3 rad/s slow: e_null", null_residual(w))
    for label, loads in (("RL lightest", static_loads(0.02, -0.01)), ("FR lightest", static_loads(-0.02, 0.01))):
        t = friction_twist(w, loads)
        print(f"    {label}: loads {np.round(loads, 1)} N -> twist {np.round(t, 4)}, slip along rollers "
              f"{np.round(1e3 * C * (R * J @ t - R * w), 1)} mm/s; least squares says {np.round(J_PLUS @ w, 4)}")


def show_scale():
    for t in ((0.30, 0.30, 0.0), (0.45, 0.20, 0.0), (0.30, 0.20, 1.0)):
        t = np.array(t)
        raw = clamp_wheels(t)
        ls, s, y = J_PLUS @ raw, scale_twist(t), scale_keep_yaw(t)
        ang = [math.degrees(math.atan2(v[1], v[0])) for v in (t, ls, s, y)]
        cur = [v[2] / math.hypot(v[0], v[1]) for v in (t, ls, s, y)]
        print(f"  twist {t}: wheels {np.round(J @ t, 2)}, clamp {np.round(raw, 2)}, e_null {null_residual(raw):+.2f}")
        for n, v, a, c in zip(("asked", "clamp, least squares", "scaled", "scaled, yaw kept"), (t, ls, s, y), ang, cur):
            print(f"    {n:22s}{np.round(v, 4)}  direction {a:6.2f} deg  curvature {c:7.3f} 1/m")
        for n, v in (("clamp, simulated", raw), ("scaled, simulated", J @ s)):
            d = drive([J_PLUS @ v] * 150, 0, cx=0.01) if n[0] == "s" else drive_rates(v, 3.0, cx=0.01)
            m = d["twist"][-50:].mean(0)
            print(f"    {n:22s}{np.round(m, 4)}  direction {math.degrees(math.atan2(m[1], m[0])):6.2f} deg  "
                  f"curvature {m[2] / math.hypot(m[0], m[1]):7.3f} 1/m, traction power lost {power_lost(d):.2f} W")


def drive_rates(rates, seconds, **plant):
    """Hold four wheel rates that may contradict each other."""
    p = MecanumPlant(**plant)
    tw, sl = [], []
    for k in range(round(seconds / 0.02)):
        p.control(list(rates), p.w)
        for _ in range(round(0.02 / p.dt)):
            p.step()
        tw.append(tuple(p.v))
        sl.append(tuple(p.slip))
    return dict(twist=np.array(tw), slip=np.array(sl), cx=plant.get("cx", 0.0))


def power_lost(d):
    s = d["slip"][-50:].mean(0)
    return float(np.sum(MU * static_loads(0.01) * s ** 2 / np.sqrt(s ** 2 + 0.06 ** 2)))


MOTIONS = {"forward": (0.3, 0.0, 0.0), "strafe": (0.0, 0.3, 0.0), "diagonal": (0.2, 0.2, 0.0), "spin": (0.0, 0.0, 1.0)}


def show_load():
    """Steady drift while strafing, against the position of the centre of mass."""
    for cx, cy in ((0, 0), (0.01, 0), (0.02, 0), (0.04, 0), (0, 0.02), (0.02, 0.02)):
        row = []
        for name in ("forward", "strafe"):
            d = drive(hold(MOTIONS[name], 4.0), 0, cx=cx, cy=cy)
            t = d["twist"][100:].mean(0)
            v = math.hypot(t[0], t[1])
            side = t[1] if name == "forward" else t[0]
            row.append(f"{name}: speed {v / 0.3:.3f}, sideways {1e3 * side / v:+6.1f} mm/m, yaw {math.degrees(t[2] / v):+6.2f} deg/m")
        print(f"  centre of mass ({1e3 * cx:.0f}, {1e3 * cy:.0f}) mm, loads {np.round(static_loads(cx, cy), 1)} N | " + " | ".join(row))


def show_floor():
    """Four stiff legs on an uneven floor: the bump under one wheel that lifts its neighbours."""
    for name, ks in (("rigid frame, hard rollers", 60e3), ("rubber rollers", 15e3), ("sprung axle", 2e3)):
        print(f"  {name}: {ks / 1e3:.0f} N/mm per wheel -> a bump of {1e3 * MASS * G / ks:.2f} mm lifts the other diagonal")
    A = np.column_stack([np.ones(4), POS])
    e = np.array([1.0, 0, 0, 0])
    print("  one corner 1 mm high, plane fit residual:", np.round(e - A @ np.linalg.lstsq(A, e, rcond=None)[0], 3))


ROUGH = 1.5                                # load moved between the diagonals by the floor, standard deviation [N]


def _drift(job):
    name, seed, rough = job
    d = drive(hold(MOTIONS[name], 10.0), seed, cx=0.01, rough=rough)
    truth, est, err = d["truth"], [np.zeros(3)], []
    for w in d["enc"]:
        est.append(move(est[-1], J_PLUS @ w, d["dt"]))
    est = np.array(est)
    n = 25                                 # half-second windows
    for a in range(50, len(truth) - n, n):
        c, s = math.cos(truth[a, 2]), math.sin(truth[a, 2])
        q = truth[a + n, :2] - truth[a, :2]
        ce, se = math.cos(est[a, 2]), math.sin(est[a, 2])
        qe = est[a + n, :2] - est[a, :2]
        err.append((c * q[0] + s * q[1] - ce * qe[0] - se * qe[1], -s * q[0] + c * q[1] + se * qe[0] - ce * qe[1],
                    truth[a + n, 2] - truth[a, 2] - est[a + n, 2] + est[a, 2]))
    size = 0.5 * (1.0 if name == "spin" else math.hypot(*MOTIONS[name][:2]))
    err = np.array(err) / size
    dist = 10 * (1.0 if name == "spin" else math.hypot(*MOTIONS[name][:2]))
    return np.r_[err.mean(0), err.std(0), np.hypot(*(truth[-1, :2] - est[-1, :2])) / dist, (truth[-1, 2] - est[-1, 2]) / dist]


def show_odom(seeds=8):
    """Wheel odometry error of each motion, as a fraction of the motion: this is where R comes from."""
    for name, rough in [(n, ROUGH) for n in MOTIONS] + [("strafe", q) for q in (0.0, 1.0, 2.0, 3.0, 4.0)]:
        r = np.array(pmap(_drift, [(name, s, rough) for s in range(seeds)]))
        m, sd = r.mean(0), np.sqrt((r[:, 3:6] ** 2).mean(0) + r[:, :3].var(0))
        unit = "per rad" if name == "spin" else "per m"
        print(f"  {name:9s}{rough:3.1f} N: bias x {1e3 * m[0]:+6.1f} y {1e3 * m[1]:+6.1f} mm, yaw {math.degrees(m[2]):+5.2f} deg {unit} | "
              f"spread x {1e3 * sd[0]:5.1f} y {1e3 * sd[1]:5.1f} mm, yaw {math.degrees(sd[2]):5.2f} deg | "
              f"end point {1e3 * np.abs(r[:, 6]).mean():6.1f} mm, heading {math.degrees(np.abs(r[:, 7]).mean()):5.2f} deg {unit}")


# --8<-- [start:ekf]
CHI2 = 16.27                              # 99.9 % point of chi-square with 3 degrees of freedom
ANISO = ((0.003, 0.012, 0.0), (0.003, 0.004, 0.0), (0.002, 0.020, 0.010))       # rows: x, y, yaw; columns: per vx, vy, omega
ISO = ((0.012, 0.012, 0.0), (0.012, 0.012, 0.0), (0.020, 0.020, 0.010))         # the same for every direction


class MecanumEkf:
    """State [x, y, theta, vx, vy, b_g, b_ax, b_ay]. The IMU predicts, the four wheel speeds correct.

    eps[i][j]: error of twist component i per unit of speed along j (vx, vy, omega), from the part `odom`.
    gate: None, "drop" (reject the whole sample) or "isolate" (look for one bad wheel, keep the other three).
    eta: calibrated true / encoder ratio of (vx, vy, omega).
    """

    def __init__(self, bias=0.0, eps=ANISO, eta=(1.0, 1.0, 1.0), gate="isolate", q_v=0.05, q_th=0.003):
        self.x = np.zeros(8)
        self.x[5] = bias
        self.P = np.diag([0, 0, 0, 0, 0, 3e-4 ** 2, 0.2 ** 2, 0.2 ** 2])
        self.maps = [np.asarray(eta)[:, None] * J_PLUS]                 # wheel rates -> twist: all four, then without j
        for j in range(4):
            fill = np.eye(4)
            fill[j] = np.where(np.arange(4) == j, 0.0, -NULL / NULL[j])
            self.maps.append(self.maps[0] @ fill)
        self.eps, self.gate, self.q_v, self.q_th, self.w, self.bad = np.asarray(eps), gate, q_v, q_th, 0.0, None

    def predict(self, gyro, acc, dt):
        w = self.w = gyro - self.x[5]
        vx, vy = self.x[3:5]
        ax, ay = acc[0] - self.x[6] + w * vy, acc[1] - self.x[7] - w * vx
        th, mx, my = self.x[2] + w * dt / 2, vx + ax * dt / 2, vy + ay * dt / 2
        c, s = math.cos(th), math.sin(th)
        dx, dy = dt * (c * mx - s * my), dt * (s * mx + c * my)
        self.x[:5] += dx, dy, w * dt, ax * dt, ay * dt
        F = np.eye(8)
        F[0, 2:5] = -dy, dt * c, -dt * s
        F[1, 2:5] = dx, dt * s, dt * c
        F[2, 5] = F[3, 6] = F[4, 7] = -dt
        F[3, 4], F[4, 3], F[3, 5], F[4, 5] = dt * w, -dt * w, -dt * vy, dt * vx
        Q = np.array([0, 0, (self.q_th * dt) ** 2, self.q_v ** 2 * dt, self.q_v ** 2 * dt, 1e-8 * dt, 1e-4 * dt, 1e-4 * dt])
        self.P = F @ self.P @ F.T + np.diag(Q)

    def wheels(self, rates, dt):
        """Correct with the body twist seen by the wheels. The null direction carries no twist: it never enters."""
        rates, H = np.asarray(rates), np.zeros((3, 8))
        H[0, 3] = H[1, 4] = 1.0
        H[2, 5] = -1.0                                                  # omega = gyro - b_g
        now = np.array([self.x[3], self.x[4], self.w])
        counts = np.diag((1e-5 * R * np.abs(rates) * dt + TICK ** 2 / 6) / (R * dt) ** 2)
        model = np.diag(self.eps ** 2 @ np.maximum(np.abs(now), (0.02, 0.02, 0.05)) ** 2)
        HPH, best = H @ self.P @ H.T, None
        self.bad = None
        for j, T in enumerate(self.maps):
            nu, Rn = T @ rates - now, T @ counts @ T.T + model
            nis = nu @ np.linalg.solve(HPH + Rn, nu)
            if best is None or nis < best[0]:
                best, self.bad = (nis, nu, Rn), j - 1 if j else None
            if j == 0 and (nis <= CHI2 or self.gate != "isolate"):
                break
        nis, nu, Rn = best
        if self.gate and nis > CHI2:                                    # not explained by any single wheel
            self.bad = "all"
            return
        gain = np.linalg.solve(HPH + Rn, H @ self.P).T
        A = np.eye(8) - gain @ H
        self.x, self.P = self.x + gain @ nu, A @ self.P @ A.T + gain @ Rn @ gain.T

    def velocity(self, v, sigma):
        """Correct with an independent body velocity (vx, vy), for example from scan matching."""
        H = np.eye(2, 8, 3)
        gain = np.linalg.solve(H @ self.P @ H.T + sigma ** 2 * np.eye(2), H @ self.P).T
        self.x, self.P = self.x + gain @ (v - self.x[3:5]), (np.eye(8) - gain @ H) @ self.P
# --8<-- [end:ekf]


def wander(seed, seconds=60.0, dt=0.02):
    """Random holonomic driving: straight, sideways, diagonal and turning pieces inside the wheel limits."""
    rng = np.random.default_rng(seed)
    kinds, out, now = ((0.3, 0, 0), (0, 0.28, 0), (0.2, 0.2, 0), (0.2, 0, 0.8), (0, 0.18, 0.6), (0, 0, 1.0)), [], np.zeros(3)
    while len(out) < seconds / dt:
        t = np.array(kinds[rng.integers(6)]) * rng.choice([-1, 1], 3) * rng.uniform(0.6, 1.0)
        for _ in range(round(rng.uniform(1.5, 3.0) / dt)):
            now = now + np.clip(t - now, -np.array([0.8, 0.8, 4.0]) * dt, np.array([0.8, 0.8, 4.0]) * dt)
            out.append(now)
    return out[:round(seconds / dt)]


CASES = {"normal": None, "jammed wheel": dict(jam={2: 0.95}), "half the counts": dict(ticks=(1, 0.5)),
         "dead, fallback": dict(ticks=(1, 0.0), open_loop=True), "body held 1 s": dict(snag=True)}
FILTERS = {"wheels only, J+": None, "+ gyro heading": "gyro", "+ strafe factor": "eta", "+ fault logic, 3 wheels": "logic",
           "EKF, isotropic R, no gate": (ISO, None, 0), "EKF, anisotropic R, no gate": (ANISO, None, 0),
           "EKF, anisotropic R, drop sample": (ANISO, "drop", 0), "EKF, anisotropic R, isolate wheel": (ANISO, "isolate", 0),
           "EKF, isotropic, isolate, LiDAR": (ISO, "isolate", 1), "EKF, anisotropic, isolate, LiDAR": (ANISO, "isolate", 1)}


def calibrate(seed=77):
    """eta = true / encoder ratio of each axis, from one run per axis with the pose known at both ends."""
    out = []
    for i, name in enumerate(("forward", "strafe", "spin")):
        d = drive(hold(MOTIONS[name], 8.0), seed, cx=0.01, rough=ROUGH)
        enc = (d["enc"] @ J_PLUS.T)[:, i].sum() * d["dt"]
        true = d["truth"][-1, 2] if name == "spin" else math.hypot(*d["truth"][-1, :2])
        out.append(true / enc)
    return tuple(out)


LIDAR_SIGMA = 0.05                        # assumed scan matching, 5 mm per 0.1 s [m/s]
ETA = (0.9999, 0.9711, 0.9991)            # output of calibrate(), printed by the part `ekf`


def _filters(job):
    seed, case = job
    end = 9.0 if case == "body held 1 s" else 11.0
    d = drive(wander(seed, 24.0), seed, [(8.0, end, CASES[case])] if CASES[case] else (), cx=0.01, rough=ROUGH)
    rng = np.random.default_rng(500 + seed)
    bias, dt = math.radians(0.8), d["dt"]
    known, out = bias + rng.normal(0, 3e-4), []
    scan = d["twist"][4::5] + rng.normal(0, LIDAR_SIGMA, (len(d["twist"][4::5]), 3))       # 10 Hz
    for spec in FILTERS.values():
        if isinstance(spec, tuple):
            f, est = MecanumEkf(known, spec[0], ETA, spec[1]), [np.zeros(3)]
            for k, (w, g, a) in enumerate(zip(d["enc"], d["gyro"], d["acc"])):
                f.predict(g + bias, a, dt)
                f.wheels(w, dt)
                if spec[2] and k % 5 == 4:
                    f.velocity(scan[k // 5, :2], LIDAR_SIGMA)
                est.append(f.x[:3].copy())
        else:
            est, t = [np.zeros(3)], np.zeros(3)
            for w, g in zip(d["enc"], d["gyro"]):
                t = robust_twist(w, g + bias - known, t[:2]) if spec == "logic" else J_PLUS @ w
                t = t * (ETA if spec in ("eta", "logic") else (1, 1, 1))
                est.append(move(est[-1], (t[0], t[1], g + bias - known if spec else t[2]), dt))
        est = np.array(est)
        out.append((ate(d["truth"], est), rpe(d["truth"], est)[0], math.degrees(abs(est[-1, 2] - d["truth"][-1, 2]))))
    return out


def show_ekf(seeds=8):
    print("  calibrated eta (true / encoder):", np.round(calibrate(), 4))
    a = np.array(pmap(_filters, [(s, c) for c in CASES for s in range(seeds)])).reshape(len(CASES), seeds, len(FILTERS), 3)
    print("  24 s of driving, fault from 8 s to 11 s; ATE mm +- sd, final heading deg")
    print(" " * 38 + "".join(f"{c:>20s}" for c in CASES))
    for i, name in enumerate(FILTERS):
        print(f"  {name:36s}" + "".join(f"{1e3 * x[:, i, 0].mean():8.0f} +-{1e3 * x[:, i, 0].std():3.0f} {x[:, i, 2].mean():5.1f}" for x in a))


def holonomic_path(n=1200, turn=True):
    """Figure eight, 1.6 m by 0.8 m; the heading keeps turning when `turn` is set. Returns x, y, theta."""
    q = np.linspace(0, 2 * math.pi, n)
    xy = np.column_stack([0.8 * np.sin(q), 0.4 * np.sin(2 * q)])
    return np.column_stack([xy, 0.9 * np.sin(q) if turn else np.zeros(n)])


def body_error(pose, target):
    c, s, d = math.cos(pose[2]), math.sin(pose[2]), target - pose
    return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], math.atan2(math.sin(d[2]), math.cos(d[2]))])


# --8<-- [start:profile]
def time_table(path, v_ref, margin=0.95):
    """Time at every path point when the speed follows |vx| + |vy| + k |omega| <= r w_max in the body frame."""
    d = np.diff(path, axis=0)
    ds = np.hypot(d[:, 0], d[:, 1])
    a = np.arctan2(d[:, 1], d[:, 0]) - (path[1:, 2] + path[:-1, 2]) / 2                 # travel direction, body frame
    reach = margin * R * W_MAX / (np.abs(np.cos(a)) + np.abs(np.sin(a)) + K * np.abs(d[:, 2]) / ds)
    return np.r_[0, np.cumsum(ds / np.minimum(v_ref, reach))]
# --8<-- [end:profile]


TRACKERS = ("clamp each wheel", "scale the twist", "scale, keep yaw", "NMPC, wheel limits inside")


def _track(job):
    """Follow the figure eight with the true pose, so that only the controller is compared."""
    how, v_ref, seed = job
    path = holonomic_path()
    p, dt, near = MecanumPlant(cx=0.01, seed=seed, rough=ROUGH), 0.02, 0
    p.pose = list(path[0])
    clock = time_table(path, v_ref)
    mpc = TreadMpc(np.eye(3), R * W_MAX, 1.2, v_ref, q=(60.0, 60.0, 15.0), r=0.02, rd=0.2, E=R * J)
    now, off, yaw, wheel, target = np.zeros(3), [], [], 0.0, np.zeros(4)
    for k in range(int(60 / dt)):
        if k % 2 == 0:                                     # 25 Hz
            pose = np.array(p.pose)
            near += int(np.hypot(*(path[near:near + 40, :2] - pose[:2]).T).argmin())
            if how == 3:
                at = clock[near] + mpc.T * np.arange(1, mpc.N + 1)
                now = mpc(pose, now, np.column_stack([np.interp(at, clock, path[:, i]) for i in range(3)]))
                target = J @ now
            else:
                ahead = path[min(near + 1, len(path) - 1)] - path[max(near - 1, 0)]
                ff = ahead / max(np.hypot(*ahead[:2]), 1e-9) * v_ref        # world twist along the path
                c, sn = math.cos(pose[2]), math.sin(pose[2])
                twist = np.array([c * ff[0] + sn * ff[1], -sn * ff[0] + c * ff[1], ff[2]])
                twist = twist + np.array([2.0, 2.0, 3.0]) * body_error(pose, path[near])
                target = (clamp_wheels(twist) if how == 0 else J @ (scale_twist if how == 1 else scale_keep_yaw)(twist))
            off.append(np.hypot(*(path[:, :2] - pose[:2]).T).min())
            yaw.append(body_error(pose, path[near])[2])
        p.control(target.tolist(), p.w)
        for _ in range(round(0.02 / p.dt)):
            p.step()
        wheel = max(wheel, abs(null_residual(target)))
        if near > len(path) - 15:
            break
    return np.sqrt(np.mean(np.square(off))), max(off), math.degrees(np.sqrt(np.mean(np.square(yaw)))), k * dt, wheel


def show_track(seeds=3):
    for v in (0.25, 0.45):
        out = np.array(pmap(_track, [(h, v, s) for h in range(4) for s in range(seeds)])).reshape(4, seeds, 5).mean(1)
        print(f"  figure eight at {v} m/s: tracking RMS mm, worst mm, heading RMS deg, time s, largest commanded e_null rad/s")
        for name, r in zip(TRACKERS, out):
            print(f"    {name:26s}{1e3 * r[0]:7.1f}{1e3 * r[1]:7.1f}{r[2]:7.2f}{r[3]:7.1f}{r[4]:7.2f}")


def skid_spin_power(w, chi_geom, track, base, loads, mu=MU):
    """Friction power of a four-wheel skid-steer turning on the spot (lesson 7.5)."""
    s = np.array([w * track / 2 * (chi_geom - 1), w * base / 2])
    return float(mu * np.sum(loads) * np.hypot(*s))


def show_energy():
    track, base = 2 * LY, 2 * LX
    chi = 1 + (base / track) ** 2
    n = static_loads()
    drag = 0.015 * MASS * G * 0.3                          # assumed rolling resistance of plain rubber tyres
    print(f"  skid-steer, same frame: chi {chi:.3f}, forward 0.3 m/s {drag:.2f} W, spin 1 rad/s {skid_spin_power(1.0, chi, track, base, n):.2f} W")
    for name, t in MOTIONS.items():
        d = drive(hold(t, 6.0), 0, rough=0.0)
        half = drive(hold(t, 3.0), 0, rough=0.0)
        tau = np.abs(np.array(d["duty"][-50:]).mean(0) - J @ t / W_MAX) * 1.2
        print(f"  mecanum {name:9s}: mechanical {(d['work'] - half['work']) / 3:.2f} W, wheel torque {np.round(tau, 3)} N m")
    print(f"  largest acceleration: plain wheels {MU * G:.2f}, mecanum {MU * G * C:.2f} m/s^2")


# --8<-- [start:mujoco]
MJ_TESTS = {"straight": (0.3, 0.0, 0.0), "strafe 90": (0.0, 0.3, 0.0), "diagonal 45": (0.2, 0.2, 0.0),
            "arc while turning": (0.2, 0.1, 0.5)}


def mujoco_motion(kind, twist, seconds=3.0, h=0.002):
    """Drive one motion in MuJoCo. kind: rollers (10 per wheel), skate (virtual roller), force (wrench on the body).

    Returns position error at the end (mm), heading error (deg), speed ratio, vertical shake (mm), us per step.
    """
    import time

    import mujoco

    import mujoco_contact_lab as mj

    m, d = mj.model(mj.mecanum_xml("skate" if kind == "force" else kind, 10, h))
    if kind == "skate":
        m.geom_surfacevel[m.geom("g0").id, 0] = 1e-9
        m.flg_surfacevel = 1
    if kind == "force":
        m.pair_friction[:, :2] = 1e-6                      # the floor only carries the weight
    rates = mj.mecanum_speeds(*twist)
    d.ctrl[:] = rates
    mass, inertia = float(m.body_subtreemass[1]), float(m.body_inertia[1][2] + 0.02)
    k = mj.LX + mj.LY
    want, z, mark = np.zeros(3), [], None
    n0, n = round(0.5 / h), round(seconds / h)
    clock = time.perf_counter()
    for i in range(n0 + n):
        rot = d.body("base").xmat.reshape(3, 3)
        if kind == "skate":
            mj.drive_skate(m, d)
        if kind == "force":                                # wrench that a slip-free set of wheels would give
            w = np.array([d.joint(f"w{j}").qvel[0] for j in range(4)])
            goal = pseudo_inverse(mj.R_W, k) @ w
            v = rot.T @ d.qvel[:3]
            turn = d.qvel[5] * np.array([-v[1], v[0]])     # acceleration of a constant body twist in the world
            f = np.clip(mass * ((goal[:2] - v[:2]) / 0.02 + turn), -0.5 * mj.MU * mass * G, 0.5 * mj.MU * mass * G)
            d.qfrc_applied[:3] = rot @ np.array([f[0], f[1], 0.0])
            d.qfrc_applied[5] = inertia * (goal[2] - d.qvel[5]) / 0.02
        mujoco.mj_step(m, d)
        yaw = math.atan2(rot[1, 0], rot[0, 0])
        if i == n0:
            mark = np.array([d.qpos[0], d.qpos[1], yaw])
        if i > n0:
            z.append(float(d.qpos[2]))
    clock = (time.perf_counter() - clock) / (n0 + n) * 1e6
    want = move(mark, twist, (n - 1) * h)
    end = np.array([d.qpos[0], d.qpos[1], math.atan2(rot[1, 0], rot[0, 0])])
    gone, ideal = np.hypot(*(end - mark)[:2]), np.hypot(*(want - mark)[:2])
    turn = math.atan2(math.sin(end[2] - want[2]), math.cos(end[2] - want[2]))
    return 1e3 * np.hypot(*(end - want)[:2]), math.degrees(turn), gone / ideal, 1e3 * float(np.std(z)), clock
# --8<-- [end:mujoco]


def show_mujoco():
    import os

    os.environ.setdefault("OMP_NUM_THREADS", "1")
    kinds = ("rollers", "skate", "force")
    print("  position error mm, heading error deg, distance ratio, shake mm, us per step (3 s, 8 kg model of section 25.7.1)")
    for name, t in MJ_TESTS.items():
        for kind in kinds:
            r = mujoco_motion(kind, t)
            print(f"    {name:18s}{kind:9s}{r[0]:7.1f}{r[1]:8.2f}{r[2]:8.3f}{r[3]:7.2f}{r[4]:7.0f}")


# --8<-- [start:truth]
def mujoco_twist(rates, cog=(0.0, 0.0), lift=None, loss=False, seconds=2.0, h=0.002):
    """Mean body twist and mean wheel rates with ten real rollers per wheel, for any four commanded rates.

    cog: battery offset in m; lift: index of a wheel mounted 4 mm too high; loss: rolling resistance of the rollers.
    """
    import mujoco

    import mujoco_contact_lab as mj

    xml = mj.mecanum_xml("rollers", 10, h).replace('pos="0 0 0.07" mass', f'pos="{cog[0]} {cog[1]} 0.07" mass')
    if lift is not None:
        sx, sy = mj.WHEELS[lift]
        at = f"{sx * mj.LX} {sy * mj.LY}"
        xml = xml.replace(f'pos="{at} {mj.R_W}"', f'pos="{at} {mj.R_W + 0.004}"')
    if loss:                                               # torque per newton of load = 0.06 x roller radius
        xml = xml.replace(f'friction="{mj.MU} 0.001 0.0001" contype', f'friction="{mj.MU} 0.001 {0.06 * 0.012}" condim="6" contype')
    m, d = mj.model(xml.replace('kv="1" forcerange="-3 3"', 'kv="20" forcerange="-3 3"'))     # stiff speed loops
    d.ctrl[:] = rates
    got, n0, n = np.zeros(7), round(0.5 / h), round(seconds / h)
    for i in range(n0 + n):
        mujoco.mj_step(m, d)
        if i >= n0:
            v = d.body("base").xmat.reshape(3, 3).T @ d.qvel[:3]
            got += (v[0], v[1], d.qvel[5], *(d.joint(f"w{j}").qvel[0] for j in range(4)))
    return got[:3] / n, got[3:] / n
# --8<-- [end:truth]


def show_truth():
    import mujoco_contact_lab as mj

    r, k = mj.R_W, mj.LX + mj.LY
    plus = pseudo_inverse(r, k)
    w = mj.mecanum_speeds(0.25, 0, 0)
    w[2] -= 3.0
    print("  wheel RL 3 rad/s slow while driving forward at 0.25 m/s")
    for name, cog in (("RL lightest", (0.05, -0.05)), ("FR lightest", (-0.05, 0.05)), ("equal loads", (0.0, 0.0))):
        t, q = mujoco_twist(w, cog)
        print(f"    {name}: MuJoCo {np.round(t, 3)}, e_null {null_residual(q):.2f} | least squares {np.round(plus @ q, 3)}, "
              f"without RL {np.round(recover_twist_3wheel(q, 2, r, k), 3)}, without FR {np.round(recover_twist_3wheel(q, 1, r, k), 3)}")
    for name, t in (("forward", (0.3, 0, 0)), ("strafe", (0, 0.3, 0)), ("spin", (0, 0, 1.0))):
        for label, cog in (("centred load", (0, 0)), ("load on the lifted corner's diagonal", (-0.02, 0.02)), ("load away from it", (0.06, -0.06))):
            a, q = mujoco_twist(mj.mecanum_speeds(*t), cog, lift=2)
            print(f"  RL mounted 4 mm high, {name}, {label}: {np.round(a, 3)}, e_null {null_residual(q):+.3f}")
    for loss in (False, True):
        for cog in (0.0, 0.02, 0.04):
            f, s = (mujoco_twist(mj.mecanum_speeds(*t), (cog, 0), loss=loss)[0] for t in ((0.3, 0, 0), (0, 0.3, 0)))
            print(f"  roller loss {loss!s:5s} centre of mass {1e3 * cog:.0f} mm ahead: forward {f[0] / 0.3:.3f}, strafe {s[1] / 0.3:.3f}, "
                  f"strafe yaw {math.degrees(s[2] / s[1]):+.2f} deg/m")


PARTS = dict(kin=show_kin, layout=show_layout, fault=show_fault, scale=show_scale, load=show_load, floor=show_floor,
             odom=show_odom, ekf=show_ekf, track=show_track, energy=show_energy, mujoco=show_mujoco, truth=show_truth)


def main(argv):
    names = argv or list(PARTS)
    for n in names:
        if n not in PARTS:
            sys.exit(f"unknown part {n!r}; choose from {', '.join(PARTS)}")
    np.set_printoptions(suppress=True, linewidth=200)
    for n in names:
        print(f"== {n}")
        PARTS[n]()


if __name__ == "__main__":
    main(sys.argv[1:])
