"""Whole drive chain of _references/esp32-4wd-amr-ros2-humble: teleop command -> control task -> wheels -> odometry.

    python3 docs/scripts/repo_a_drive_lab.py            # every table of the page
    python3 docs/scripts/repo_a_drive_lab.py reverse    # one part: limits reverse latency stamps slip lowspeed mujoco

`Firmware` follows firmware_esp32/src/control_task.cpp line by line (50 Hz, single-channel encoders).
The motor is `Wheel` of chapter 2: first order, 80 ms, Coulomb friction. It was not measured on the robot.
Units are SI. Requires numpy; the part `mujoco` also needs mujoco, xacro and the clone in _references/.
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import ch01_diff_drive as c1  # noqa: E402
import ch02_wheel_pid as c2  # noqa: E402
import estimation_ekf2d as ekf  # noqa: E402

R, L = 0.055, 0.223                       # m, robot_config.h:3-4
V_MAX, W_MAX = 0.40, 3.0                  # robot_config.h:23-24
WHEEL_MAX, WHEEL_REAL = 15.0, 10.0        # rad/s: limit in the code (:22), what the motor model reaches (:18)


# --8<-- [start:limits]
def wheel_speeds(v, w):
    return (v - w * L / 2) / R, (v + w * L / 2) / R


def scaled(v, w, top):
    """limitWheelSpeeds(): one factor for both wheels keeps the curvature w / v."""
    k = min(1.0, top / max(map(abs, wheel_speeds(v, w))))
    return v * k, w * k


def clipped(v, w, top=WHEEL_REAL):
    """What the robot does when `top` is above what the motors reach: every wheel saturates on its own."""
    wl, wr = (max(-top, min(top, x)) for x in wheel_speeds(v, w))
    return R * (wl + wr) / 2, R * (wr - wl) / L
# --8<-- [end:limits]


# --8<-- [start:encoder]
class SingleChannel:
    """isrSingle(): counts every edge of one channel with the sign of the last command."""

    def __init__(self, wheel):
        self.wheel, self.last, self.count, self.dir = wheel, wheel.edges, 0, 1

    def read(self):
        """Edges since the last call, all with one direction. Inside one period the wheel turns one way."""
        now = self.wheel.edges
        self.count += self.dir * abs(now - self.last)
        self.last = now
        return self.count


class Quadrature(SingleChannel):
    """Both channels: the sign comes from the wheel itself."""

    def read(self):
        self.count += self.wheel.edges - self.last
        self.last = self.wheel.edges
        return self.count
# --8<-- [end:encoder]


# --8<-- [start:firmware]
class Firmware:
    """controlTask(): order of the steps as in control_task.cpp:91-243. `guard` and `ramp` are upgrade V1."""

    def __init__(self, wheels, encoder=SingleChannel, guard=False, ramp=None):
        self.enc = [encoder(w) for w in wheels]
        self.pid = [c2.RepoA(), c2.RepoA()]
        self.vel, self.prev, self.pose = [0.0, 0.0], [0, 0], (0.0, 0.0, 0.0)
        self.guard, self.ramp, self.cmd = guard, ramp, [0.0, 0.0]

    def step(self, v, w, dt=c2.T):
        if self.ramp:                                                   # V1: (m/s^2, rad/s^2)
            for i, (goal, a) in enumerate(zip((v, w), self.ramp)):
                self.cmd[i] += max(-a * dt, min(a * dt, goal - self.cmd[i]))
            v, w = self.cmd
        turn = [0.0, 0.0]
        for i, e in enumerate(self.enc):                                # 1. ticks -> speed (EMA)
            n = e.read()
            turn[i], self.prev[i] = (n - self.prev[i]) * c2.Q_EDGE, n
            self.vel[i] += c2.ALPHA * (turn[i] / dt - self.vel[i])
        self.pose = c1.odom_step(self.pose, turn[0] * R, turn[1] * R, L)        # 2. odometry
        target = [x if abs(x) >= 0.1 else 0.0 for x in wheel_speeds(v, w)]      # 3. command
        if self.guard:                                                  # V1: brake first, reverse at standstill
            for i in (0, 1):
                if target[i] * self.enc[i].dir < 0 and abs(self.vel[i]) > 0.3:
                    target[i] = 0.0
        duty = [0.0, 0.0]
        for i, p in enumerate(self.pid):                                # 4. feedforward + PID per wheel
            if target[i] == 0.0:
                p.pid.reset()
            else:
                u = p.update(target[i], self.vel[i], dt)
                duty[i] = max(u, 0.0) if target[i] > 0 else min(u, 0.0)         # singleChannelDuty()
        for i, e in enumerate(self.enc):                                # 5. direction = sign of the command
            if target[i]:
                e.dir = 1 if target[i] > 0 else -1
        return duty
# --8<-- [end:firmware]


def drive(profile, encoder=SingleChannel, **upgrade):
    """profile: [(v, w, seconds)]. Returns true pose, odometry pose, log (t, w_left, w_right, vel_left, vel_right)."""
    wheels = [c2.Wheel(), c2.Wheel()]
    fw, true, log = Firmware(wheels, encoder, **upgrade), (0.0, 0.0, 0.0), []
    t = 0.0
    for v, w, seconds in profile:
        for _ in range(round(seconds / c2.T)):
            duty = fw.step(v, w)
            before = [x.angle for x in wheels]
            for x, u in zip(wheels, duty):
                x.step(u, sub=20)
            true = c1.odom_step(true, *((x.angle - b) * R for x, b in zip(wheels, before)), L)
            t += c2.T
            log.append((t, wheels[0].w, wheels[1].w, *fw.vel))
    fw.step(0, 0)                                                       # counts the last period
    return np.array(true), np.array(fw.pose), np.array(log)


def cmd_age(rates, wire, trials=4000, seed=0):
    """Age (s) of a scan when its command reaches the motor: free-running tasks at `rates` [Hz] plus fixed delays."""
    rng = np.random.default_rng(seed)
    t = np.zeros(trials)
    for hz in rates:                      # every task starts at a random phase and reads the newest input
        period = 1.0 / hz
        phase = rng.uniform(0, period, trials)
        t = np.ceil((t - phase) / period) * period + phase
    return t + wire


# --8<-- [start:pursuit]
def pursuit_margin(v, lookahead):
    """Pure pursuit near a straight line: y'' = -(2 v / L) y' - (2 v^2 / L^2) y, so with a = v / L

    crossover omega = a sqrt(2 + sqrt 8), phase margin = atan(omega / a), delay margin = PM / omega.
    Returns (omega [rad/s], phase margin [rad], delay margin [s])."""
    a = v / lookahead
    omega = a * math.sqrt(2 + math.sqrt(8))
    pm = math.atan(omega / a)
    return omega, pm, pm / omega
# --8<-- [end:pursuit]


# --8<-- [start:mujoco]
class MujocoRobot:
    """The same firmware on the twin of docs/scripts/mujoco_robots.py: torque in, contact and slip out."""

    def __init__(self, urdf, stall=0.6, no_load=15.385, friction=0.21):
        import mujoco
        import mujoco_robots
        spec = mujoco_robots.amr(urdf)
        for side in ("left", "right"):
            spec.joint(f"{side}_wheel_joint").frictionloss = friction       # 0.35 duty of dead zone
        self.mj, self.m = mujoco, spec.compile()
        self.d = mujoco.MjData(self.m)
        self.m.actuator_gainprm[:], self.m.actuator_biasprm[:] = 0, 0       # no velocity servo, torque only
        self.q = [self.m.joint(f"{s}_wheel_joint").qposadr[0] for s in ("left", "right")]
        self.v = [self.m.joint(f"{s}_wheel_joint").dofadr[0] for s in ("left", "right")]
        self.stall, self.no_load = stall, no_load
        for _ in range(500):
            mujoco.mj_step(self.m, self.d)
        self.zero = self.pose()

    def pose(self):
        x, y, _, w, _, _, z = self.d.qpos[:7]
        return np.array([x, y, 2 * math.atan2(z, w)])

    def wheels(self):
        return [MujocoWheel(self, i) for i in (0, 1)]

    def step(self, duty, seconds=c2.T):
        for _ in range(round(seconds / self.m.opt.timestep)):
            for i in (0, 1):
                self.d.qfrc_applied[self.v[i]] = self.stall * (duty[i] - self.d.qvel[self.v[i]] / self.no_load)
            self.mj.mj_step(self.m, self.d)


class MujocoWheel:
    def __init__(self, robot, i):
        self.robot, self.i, self.start = robot, i, robot.d.qpos[robot.q[i]]

    @property
    def angle(self):
        return self.robot.d.qpos[self.robot.q[self.i]] - self.start

    @property
    def edges(self):
        return math.floor(self.angle / c2.Q_EDGE)


def drive_mujoco(urdf, profile, encoder=SingleChannel, **upgrade):
    robot = MujocoRobot(urdf)
    fw = Firmware(robot.wheels(), encoder, **upgrade)
    for v, w, seconds in profile:
        for _ in range(round(seconds / c2.T)):
            robot.step(fw.step(v, w))
    fw.step(0, 0)
    return robot.pose() - robot.zero, np.array(fw.pose)
# --8<-- [end:mujoco]


def urdf_of_repo():
    import xacro
    path = Path(__file__).resolve().parents[2] / ("_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/"
                                                  "amr_description/urdf/amr_3wd.urdf.xacro")
    return xacro.process_file(str(path), mappings={"use_meshes": "false"}).toxml()


def traction(urdf, mu=0.9):
    """Load on the two driven wheels (N), acceleration at which they slip (m/s^2), motor force at standstill (N)."""
    r = MujocoRobot(urdf)
    m, d = r.m, r.d
    r.mj.mj_subtreeVel(m, d)
    mass, x = m.body_subtreemass[1], d.subtree_com[1][0] - d.qpos[0]
    load = mass * 9.81 * (1 - x / 0.18)                                 # caster at x = 0.18 carries the rest
    return mass, x, load, mu * load / mass, 2 * (r.stall - 0.21) / R


RAMP = (0.8, 2.0)                         # m/s^2, rad/s^2: the limits velocity_smoother already uses


def show_mujoco():
    urdf = urdf_of_repo()
    mass, x, load, a, force = traction(urdf)
    print(f"mass {mass:.2f} kg, centre {x * 1e3:.0f} mm in front of the axle, driven wheels carry {load:.1f} N of "
          f"{mass * 9.81:.1f} N: slip above {a:.1f} m/s^2; motors can push {force:.0f} N = {force / mass:.0f} m/s^2")
    print("profile                 variant            true (m, m, deg)            odom (m, m, deg)       error (mm)")
    for name, profile in {"0 -> 0.40 for 2 s": [(0.4, 0, 2), (0, 0, 1)],
                          "0.40 -> -0.40": [(0.4, 0, 2), (-0.4, 0, 2), (0, 0, 1.5)],
                          "spin 1 rad/s for 6.28 s": [(0, 1, 6.28), (0, 0, 1)],
                          "arc 0.2, 0.4 for 6 s": [(0.2, 0.4, 6), (0, 0, 1)]}.items():
        for label, kw in (("code", {}), ("quadrature", {"encoder": Quadrature}), ("V1 ramp", {"ramp": RAMP}),
                          ("V1 ramp + guard", {"ramp": RAMP, "guard": True})):
            a, b = drive_mujoco(urdf, profile, **kw)
            f = lambda p: f"{p[0]:7.3f} {p[1]:7.3f} {math.degrees(p[2]):7.1f}"        # noqa: E731
            print(f"{name:23s} {label:16s} {f(a)}     {f(b)}   {np.hypot(*(b - a)[:2]) * 1e3:7.0f}")


def show_limits():
    print("command        wheels (rad/s)    code limit 15      robot (each wheel clipped at 10)   V1: scaled to 10")
    for v, w in ((0.40, 1.0), (0.40, 1.345), (0.40, 2.0), (0.40, 3.0), (0.20, 3.0)):
        a, b, c = scaled(v, w, WHEEL_MAX), clipped(v, w), scaled(v, w, WHEEL_REAL)
        print(f"({v:.2f}, {w:.3f})  {wheel_speeds(v, w)[0]:6.2f} {wheel_speeds(v, w)[1]:6.2f}   R {a[0] / a[1]:.3f} m   "
              f"v {b[0]:.3f} w {b[1]:.3f} R {b[0] / b[1]:.3f} m   v {c[0]:.3f} w {c[1]:.3f} R {c[0] / c[1]:.3f} m")
    print(f"largest w at v = 0.40 without saturation: {(WHEEL_REAL * R - 0.40) / (L / 2):.3f} rad/s")


def show_reverse():
    print("profile                               true x (m)  odom x (m)  error (mm)   true yaw  odom yaw  error (deg)")
    cases = {"0.40 -> -0.40": [(0.40, 0, 2), (-0.40, 0, 2), (0, 0, 1)],
             "0.20 -> -0.20": [(0.20, 0, 2), (-0.20, 0, 2), (0, 0, 1)],
             "0.40 -> stop 1 s -> -0.40": [(0.40, 0, 2), (0, 0, 1), (-0.40, 0, 2), (0, 0, 1)],
             "turn +2 -> -2 rad/s": [(0, 2, 2), (0, -2, 2), (0, 0, 1)]}
    for name, profile in cases.items():
        for label, kw in (("code", {}), ("quadrature", {"encoder": Quadrature}), ("V1 guard", {"guard": True}),
                          ("V1 ramp", {"ramp": RAMP})):
            a, b, _ = drive(profile, **kw)
            e = b - a
            print(f"{name:26s} {label:10s} {a[0]:9.3f} {b[0]:11.3f} {e[0] * 1e3:10.1f}   {math.degrees(a[2]):9.1f} "
                  f"{math.degrees(b[2]):9.1f} {math.degrees(e[2]):9.1f}")


def show_latency():
    """Odometry sample -> controller -> smoother -> micro-ROS task -> control task -> wheel."""
    nav = cmd_age((10, 20, 50, 50), 0.006)
    print(f"Nav2 (10 Hz) + smoother (20 Hz) + ESP32 (50 + 50 Hz) + 6 ms network: mean {nav.mean() * 1e3:.0f} ms, "
          f"95 % {np.percentile(nav, 95) * 1e3:.0f} ms, worst {(0.1 + 0.05 + 0.02 + 0.02 + 0.006) * 1e3:.0f} ms")
    seen = cmd_age((5, 5, 10, 20, 50, 50), 0.008) + np.random.default_rng(1).uniform(0, 0.2, 4000)
    print(f"new obstacle -> beam (5 Hz) -> end of revolution -> local costmap (5 Hz) -> controller ... -> wheel: "
          f"mean {seen.mean() * 1e3:.0f} ms, 95 % {np.percentile(seen, 95) * 1e3:.0f} ms, "
          f"{0.2 * np.percentile(seen, 95) * 1e3:.0f} mm at 0.20 m/s")
    for v in (0.10, 0.20, 0.30):
        la = min(max(1.5 * v, 0.25), 0.7)
        om, pm, dm = pursuit_margin(v, la)
        print(f"RPP v {v:.2f} m/s, lookahead {la:.2f} m: crossover {om:.2f} rad/s, phase margin {math.degrees(pm):.1f} deg, "
              f"delay margin {dm:.2f} s, 0.2 s of delay costs {math.degrees(0.2 * om):.0f} deg")
    one = cmd_age((50, 50), 0.006)
    print(f"ESP32 part alone: mean {one.mean() * 1e3:.0f} ms, 95 % {np.percentile(one, 95) * 1e3:.0f} ms")
    for v in (0.10, 0.20, 0.40):
        print(f"v = {v:.2f} m/s: {v * nav.mean() * 1e3:.0f} mm travelled during the mean delay, "
              f"{v * (nav.mean() + 0.02 + c2.TAU) * 1e3:.0f} mm with the EMA and the motor lag")


def show_stamps(seconds=10.0):
    """30 Hz publisher that sends the newest 50 Hz sample."""
    t = np.arange(0, seconds, 1 / 30) + 0.003
    stamps = np.floor(t / 0.02) * 0.02
    gaps = np.round(np.diff(stamps) * 1e3).astype(int)
    values, n = np.unique(gaps, return_counts=True)
    print("gap between odom stamps (ms): count", dict(zip(values.tolist(), n.tolist())))
    print(f"speed from positions divided by 1/30 s instead of the stamps: {values.min() / 33.3 - 1:+.0%} ... "
          f"{values.max() / 33.3 - 1:+.0%}")
    for ppm in (20, 40, 80):
        print(f"crystal {ppm} ppm: {ppm * 1e-6 * 10 * 1e3:.1f} ms drift in the 10 s between two synchronisations")


def show_slip(seeds=6, laps=3):
    """Square laps of chapter 03 with a 0.5 s wheel slip: encoders alone against EKF with gyro and gate."""
    rows = {"encoder": [], "EKF, no gate": [], "EKF + gate": []}
    for s in range(seeds):
        truth, enc, gyro = ekf.simulate(seed=s, laps=laps)
        runs = {"encoder": ekf.dead_reckoning(enc), "EKF, no gate": ekf.run_ekf(enc, gyro, gate=math.inf)[0],
                "EKF + gate": ekf.run_ekf(enc, gyro)[0]}
        for k, out in runs.items():
            d = out[:, :3] - truth
            rows[k].append((np.sqrt((d[:, 0] ** 2 + d[:, 1] ** 2).mean()), np.hypot(d[-1, 0], d[-1, 1]),
                            abs(math.degrees(d[-1, 2]))))
    for k, v in rows.items():
        m = np.mean(v, axis=0)
        print(f"{k:14s} ATE rmse {m[0] * 1e3:6.0f} mm   end point {m[1] * 1e3:6.0f} mm   end yaw {m[2]:5.1f} deg")


def show_lowspeed():
    print("target (rad/s)  body        edges per 20 ms   ripple of vel (rad/s)   mean speed")
    for name, v, w in (("spin 0.4 rad/s", 0, 0.4), ("v 0.10 m/s", 0.10, 0), ("v 0.20 m/s", 0.20, 0), ("v 0.40 m/s", 0.40, 0)):
        target = wheel_speeds(v, w)[1]
        _, _, log = drive([(v, w, 6)])
        late = log[log[:, 0] > 3]
        print(f"{target:8.2f}        {name:14s} {target * c2.T / c2.Q_EDGE:8.2f}   {late[:, 4].std():14.2f} "
              f"({late[:, 4].std() / target * 100:.0f} %)   {late[:, 2].mean():14.2f}")


PARTS = {"limits": show_limits, "reverse": show_reverse, "latency": show_latency, "stamps": show_stamps,
         "slip": show_slip, "lowspeed": show_lowspeed, "mujoco": show_mujoco}


def main(argv):
    for name in argv or PARTS:
        print(f"=== {name}")
        PARTS[name]()


if __name__ == "__main__":
    main(sys.argv[1:])
