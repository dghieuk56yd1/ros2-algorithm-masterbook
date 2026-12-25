"""Closed loop of _references/esp32-eye-in-hand-arm-ros2-humble, simulated with the code of that repo.

    python3 docs/scripts/repo_c_ibvs_lab.py            # every table of the page, about one minute
    python3 docs/scripts/repo_c_ibvs_lab.py servo      # one part, see PARTS at the end

Needs numpy, pyyaml, xacro and the clone in _references/. ibvs.py, kinematics.py and planner.py of the repo
run unmodified. MoveIt Servo, the trajectory controller, the ESP32 and the hobby servos are models written
here from their source code; camera delay, servo lag and sag are assumptions (see `Plant`).
"""
import math
import re
import sys
import tempfile
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2] / "_references/esp32-eye-in-hand-arm-ros2-humble"
SRC = REPO / "ros2_ws/src"
sys.path[:0] = [str(Path(__file__).resolve().parent), str(SRC / "arm_ibvs")]
ARM = ["joint1", "joint2", "joint3", "joint4", "joint5"]
IBVS = ["joint1", "joint2", "joint3", "joint5"]
F_TRUE, F_REPO, CX, CY = 764.0, 600.0, 320.0, 240.0          # px: log of the author, committed yaml


def urdf():
    """The xacro of the repo without its ros2_control part (which needs a ROS workspace to resolve)."""
    import xacro
    text = (SRC / "arm_description/urdf/arm.urdf.xacro").read_text()
    text = re.sub(r"<xacro:include.*?/>|<xacro:arm_ros2_control.*?/>", "", text)
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "arm.xacro"
        path.write_text(text)
        return xacro.process_file(str(path)).toxml()


def settings():
    import yaml
    return yaml.safe_load((SRC / "arm_ibvs/config/ibvs.yaml").read_text())["ibvs_node"]["ros__parameters"]


# --8<-- [start:servo_ratio]
def servo_ratio(lag):
    """Steady speed / commanded speed of MoveIt Servo (Humble) that reads its own position `lag` cycles late.

    x[k] = y[k-1-lag] + delta,  y[k] = 0.4 x[k] + 0.4 x[k-1] + 0.2 y[k-1]   (Butterworth, coefficient 1.5)
    """
    return 1.0 / (1.75 + lag)
# --8<-- [end:servo_ratio]


# --8<-- [start:butterworth]
class Butterworth:
    """online_signal_smoothing::ButterworthFilter of moveit2, branch humble."""

    def __init__(self, q, coeff=1.5):
        self.x, self.y = np.array(q, float), np.array(q, float)
        self.scale, self.feedback = 1 / (1 + coeff), 1 - coeff

    def step(self, new):
        self.y = self.scale * (self.x + new - self.feedback * self.y)
        self.x = np.array(new, float)
        return self.y
# --8<-- [end:butterworth]


# --8<-- [start:pwm]
def pwm_step(bits=10, period_us=20000.0, us_per_deg=2000.0 / 180.0):
    """Smallest angle step (deg) of a servo driven by an LEDC timer of `bits` bits at 50 Hz."""
    return period_us / 2 ** bits / us_per_deg


def through_pwm(deg, bits, min_us=500.0, us_per_deg=2000.0 / 180.0, period_us=20000.0):
    """write_servo() of the firmware followed by usToTicks() of ESP32Servo: both truncate."""
    us = np.floor(min_us + us_per_deg * deg)
    tick = period_us / 2 ** bits
    return (np.floor(us / tick) * tick - min_us) / us_per_deg
# --8<-- [end:pwm]


def smooth_step(target, vmax, acc, dt, pos, vel):
    """Port of motion.h (checked against the C++ source in the tests)."""
    err = target - pos
    dist = abs(err)
    want = min(math.sqrt(2 * acc * dist), vmax)
    want = -want if err < 0 else want
    dv = acc * dt
    vel = vel + dv if want > vel + dv else vel - dv if want < vel - dv else want
    step = vel * dt
    if step * err >= 0 and abs(step) >= dist:
        return target, err / dt
    return pos + step, vel


class Plant:
    """Everything between a joint command and the real joint angles, plus the camera."""

    VMAX = np.array([45.0, 60.0, 90.0, 120.0, 120.0])        # deg/s, main.cpp + config.h (calibrated zero = 90)
    ACC = np.array([90.0, 240.0, 240.0, 240.0, 240.0])

    def __init__(self, q0, bits=10, sag=0.0, servo_tau=0.04, offset=None):
        self.cmd = np.degrees(np.array(q0, float))           # last J line
        self.cur, self.vel = self.cmd.copy(), np.zeros(5)    # firmware pose
        self.real = self.cmd.copy()                          # horn angle
        self.bits, self.sag, self.tau = bits, sag, servo_tau
        self.offset = np.zeros(5) if offset is None else np.degrees(offset)

    def firmware(self, dt=0.01):
        for i in range(5):
            self.cur[i], self.vel[i] = smooth_step(self.cmd[i], self.VMAX[i], self.ACC[i], dt, self.cur[i], self.vel[i])

    def servo(self, dt):
        goal = through_pwm(self.cur + 90.0, self.bits) - 90.0 if self.bits else self.cur
        self.real += (goal - self.real) * dt / self.tau

    def q(self):
        """Real joint angles (rad): zero error and gravity sag of the shoulder included."""
        real = np.radians(self.real + self.offset)
        real[1] += self.sag
        return real


class Servo:
    """MoveIt Servo, 34 ms, JointJog in speed units: joint state + step, then the low-pass filter."""

    def __init__(self, q):
        self.filter, self.last = Butterworth(q), np.array(q, float)

    def step(self, state, vel, dt=0.034):
        self.last = self.filter.step(np.asarray(state) + vel * dt).copy()
        return self.last


class Trajectory:
    """joint_trajectory_controller with one point: straight line from the last command."""

    def __init__(self, q):
        self.start = self.goal = np.array(q, float)
        self.t0, self.dur = 0.0, 1e-9

    def new(self, now, start, goal, dur):
        self.t0, self.start, self.goal, self.dur = now, np.array(start), np.array(goal), dur

    def sample(self, now):
        s = min(max((now - self.t0) / self.dur, 0.0), 1.0)
        return self.start + s * (self.goal - self.start)


def speed_ratio(state_delay=0.0, speed=0.3, seconds=6.0, echo=False):
    """Real speed / asked speed when Servo, controller and joint_states run at their own rates."""
    q = np.zeros(5)
    servo, traj, plant = Servo(q), Trajectory(q), Plant(q, bits=0)
    states, cmd, out = [(0.0, q.copy())], q.copy(), []
    vel = np.array([0, 0, speed, 0, 0.0])
    for k in range(round(seconds * 1000)):
        t = k * 1e-3
        if k % 20 == 0:                                      # controller_manager: read, update, write
            seen = np.radians(plant.cur) if echo else cmd
            states.append((t, seen.copy()))
            cmd = traj.sample(t)
            plant.cmd = np.degrees(cmd)
        if k % 34 == 7:
            state = ([s for ts, s in states if ts <= t - state_delay] or [q])[-1]
            traj.new(t, cmd, servo.step(state, vel), 0.034)
            states = states[-60:]
        if k % 10 == 0:
            plant.firmware()
        out.append(cmd[2])
    half = len(out) // 2
    return (out[-1] - out[half]) / ((len(out) - 1 - half) * 1e-3) / speed


# ---------------------------------------------------------------------------- geometry
class Robot:
    def __init__(self, camera_shift=(0.0, 0.0, 0.0), camera_tilt=(0.0, 0.0, 0.0)):
        from arm_ibvs.kinematics import Chain, axis_angle
        xml = urdf()
        self.cam, self.tool = Chain(xml, "base_link", "camera_optical_frame"), Chain(xml, "base_link", "tool0")
        self.limits = {n: (float(a), float(b)) for n, a, b in re.findall(
            r'<joint name="(\w+)" type="revolute">.*?<limit [^>]*?lower="([-\d.]+)" upper="([-\d.]+)"', xml, re.S)} \
            or self._limits(xml)
        tilt = np.linalg.norm(camera_tilt)
        self.fix = np.eye(4)                                 # error of the URDF, in the optical frame
        self.fix[:3, :3] = axis_angle(np.array(camera_tilt), tilt) if tilt else np.eye(3)
        self.fix[:3, 3] = camera_shift

    @staticmethod
    def _limits(xml):
        import xml.etree.ElementTree as ET
        out = {}
        for j in ET.fromstring(xml).findall("joint"):
            lim = j.find("limit")
            if lim is not None and lim.get("lower") is not None:
                out[j.get("name")] = (float(lim.get("lower")), float(lim.get("upper")))
        return out

    def true_camera(self, q):
        return self.cam.fk(dict(zip(ARM, q))) @ self.fix

    def pixel(self, q, p):
        t = self.true_camera(q)
        c = t[:3, :3].T @ (np.asarray(p) - t[:3, 3])
        return np.array([CX + F_TRUE * c[0] / c[2], CY + F_TRUE * c[1] / c[2]]), c[2]


def plane_depth(cam, uv, f, height):
    """IbvsNode.depth(), source `plane`: ray through the pixel, cut with the plane z = height."""
    d = cam[:3, :3] @ np.array([(uv[0] - CX) / f, (uv[1] - CY) / f, 1.0])
    return (height - cam[2, 3]) / d[2]


# --8<-- [start:taught]
def taught_point(cfg):
    """Object on the gripper axis `reach_distance` below the finger tips, in the optical frame (m).

    Returns (where the URDF puts it, where the taught pixel says it is)."""
    z = 0.100 + cfg["reach_distance"] - 0.031                # tool_l + reach - camera height above joint5
    seen = np.array(cfg["target_offset_px"]) * z / F_TRUE
    return np.array([0.0, 0.045, z]), np.array([seen[0], seen[1], z])
# --8<-- [end:taught]


# ---------------------------------------------------------------------------- whole pick
def pick(robot, cfg, target, f_model=F_TRUE, bits=10, sag=0.0, seed=0, noise_px=0.7, cam_hz=18.5, cam_delay=0.09,
         through_servo=True, jog_scale=None, gain=None, compensate=False, offset=None, seconds=60.0, height=0.02,
         grasp_back=None, reach=True):
    """SEARCH pose -> ALIGN -> APPROACH -> REACH. Returns a dict with times and the final error (m)."""
    from arm_ibvs.ibvs import ibvs_joint_velocity
    from arm_ibvs.planner import plan_line
    rng = np.random.default_rng(seed)
    q0 = np.array(cfg["search_pose"], float)
    plant = Plant(q0, bits, sag, offset=offset)
    servo, traj = Servo(q0), Trajectory(q0)
    cmd, state, history = q0.copy(), q0.copy(), [(0.0, q0.copy())]
    frames, seen, jog = [], None, None
    phase, count, t_align, trace = "ALIGN", 0, None, []
    gain = cfg["gain"] if gain is None else gain
    scale = cfg["jog_scale"] if jog_scale is None else jog_scale
    back = cfg["grasp_back"] if grasp_back is None else grasp_back
    z_star = cfg["grasp_depth"]
    s_star = np.array([cfg["target_offset_px"][0] / f_model, cfg["target_offset_px"][1] / f_model - back / z_star, z_star])
    vel, next_cam, peak = np.zeros(5), 0.0, 0.0
    lo = [robot.limits[n][0] for n in IBVS]
    hi = [robot.limits[n][1] for n in IBVS]
    idx = [ARM.index(n) for n in IBVS]
    for k in range(round(seconds * 500)):
        t = k * 2e-3
        plant.servo(2e-3)
        if t >= next_cam:
            uv, z = robot.pixel(plant.q(), target)
            frames.append((t + cam_delay, t, uv + rng.normal(0, noise_px, 2)))
            next_cam += 1 / cam_hz
        while frames and frames[0][0] <= t:
            seen = frames.pop(0)
        if k % 10 == 0:                                      # 50 Hz: read, update, write
            state = cmd.copy()
            history.append((t, state))
            cmd = traj.sample(t)
            plant.cmd = np.degrees(cmd)
        if k % 5 == 0:
            plant.firmware()
        if k % 17 == 3:                                      # 29.4 Hz: IBVS, then Servo
            if seen is not None:
                q = dict(zip(ARM, state))
                q_img = q
                if compensate:                               # state at the moment the picture was taken
                    q_img = dict(zip(ARM, min(history, key=lambda h: abs(h[0] - seen[1] + 0.05))[1]))
                uv = seen[2]
                z = plane_depth(robot.cam.fk(q_img), uv, f_model, height)
                if compensate:                               # point on the table, seen from the pose of now
                    c = robot.cam.fk(q_img)
                    p = c[:3, 3] + c[:3, :3] @ (np.array([(uv[0] - CX) / f_model, (uv[1] - CY) / f_model, 1.0]) * z)
                    now = robot.cam.fk(q)
                    c = now[:3, :3].T @ (p - now[:3, 3])
                    s = np.array([c[0] / c[2], c[1] / c[2], c[2]])
                else:
                    s = np.array([(uv[0] - CX) / f_model, (uv[1] - CY) / f_model, z])
                w = (1.0, 1.0, 0.0) if phase == "ALIGN" else (1.0, 1.0, 1.0)
                jc = robot.cam.jacobian(q, IBVS, frame="tip")
                qd, e = ibvs_joint_velocity(s, s_star, jc, gain, w, cfg["damping"], cfg["max_joint_vel"],
                                            [q[n] for n in IBVS], lo, hi, cfg["limit_margin"])
                jog = qd if jog is None else jog + cfg["jog_filter"] * (qd - jog)
                vel = np.zeros(5)
                vel[idx] = jog * scale
                trace.append((t, *e))
                centred = abs(e[0]) < cfg["align_tol"] and abs(e[1]) < cfg["align_tol"]
                count = count + 1 if centred else 0
                if phase == "ALIGN" and count >= cfg["align_cycles"]:
                    phase, count, t_align = "APPROACH", 0, t
                elif phase == "APPROACH" and centred and abs(e[2]) < cfg["depth_tol"]:
                    break
            goal = servo.step(state, vel) if through_servo else np.asarray(cmd) + vel * 0.034
            traj.new(t, cmd, goal, 0.034)
            peak = max(peak, float(np.abs(vel).max()))
    else:
        return {"ok": False, "t_align": t_align, "t": seconds, "trace": np.array(trace), "q": state}
    out = {"ok": True, "t_align": t_align, "t": t, "trace": np.array(trace), "q": state, "s": s, "s_star": s_star}
    if reach:
        q = dict(zip(ARM, state))
        path, done = plan_line(robot.tool, q, IBVS, robot.tool.fk(q)[:3, 2], cfg["reach_distance"], robot.limits,
                               cfg["min_tool_z"])
        q_end = np.array([path[-1][n] for n in ARM])
        plant.cur = np.degrees(q_end)
        for _ in range(500):
            plant.servo(2e-3)
        real = robot.tool.fk(dict(zip(ARM, plant.q())))
        want = np.array(target, float) - np.array([math.cos(q_end[0]), math.sin(q_end[0]), 0]) * back
        out |= {"error": real[:3, 3] - want, "tool": real, "reach": done, "q_end": q_end,
                "pre": robot.tool.fk(q)}
    return out


def matched_robot(cfg):
    """True camera moved so that the taught pixel really means 'object on the gripper axis'."""
    expected, seen = taught_point(cfg)
    return Robot(camera_shift=expected - seen)


# ---------------------------------------------------------------------------- tables
def show_servo():
    print("lag (cycles)  speed ratio 1/(1.75+lag)")
    for lag in (0, 1, 2, 3, 4):
        print(f"{lag:8d}      {servo_ratio(lag):.3f}  = 1/{1 / servo_ratio(lag):.2f}")
    print("with the 50 Hz controller and the 34 ms Servo cycle, joint_states later by:")
    for echo in (False, True):
        row = [1 / speed_ratio(d * 1e-3, echo=echo) for d in (0, 10, 20, 30, 40, 50)]
        print(f"  state = {'echo of the ESP32' if echo else 'last command':18s} 0..50 ms -> 1/" +
              ", 1/".join(f"{r:.2f}" for r in row))


def show_budget():
    """Serial link and closed loop delay."""
    j = len("J" + ",-0.1234" * 6 + "\n")
    s, r = len("S" + ",-0.1234" * 6 + "\n"), len("R,0.123\n")
    print(f"J line {j} B x 50 Hz = {j * 50} B/s of 11520 ({j * 50 / 115.2:.0f} %), S+R {s * 50 + r * 20} B/s "
          f"({(s * 50 + r * 20) / 115.2:.0f} %); J on the wire {j / 11.52:.1f} ms")
    print(f"longest pulseIn 15 ms holds {15 * 11.52:.0f} B of RX, one J every 20 ms: {15 / 20:.2f} line")


def show_pwm():
    robot, cfg = Robot(), settings()
    for bits in (10, 12, 14, 16):
        print(f"{bits} bit: tick {20000 / 2 ** bits:6.2f} us, step {pwm_step(bits):.4f} deg")
    q = dict(zip(ARM, cfg["search_pose"]))
    q_low = grasp_pose(robot, cfg)
    for name, pose in (("search", q), ("grasp", q_low)):
        j = robot.tool.jacobian(pose, ARM, frame="base")[:3]
        step = np.radians(pwm_step(10))
        print(f"{name}: one tick moves the finger tips (mm)", np.round(np.linalg.norm(j, axis=0) * step * 1e3, 1),
              f"vertical {np.round(np.abs(j[2]) * step * 1e3, 1)}")
    rng = np.random.default_rng(0)
    base = np.array([q_low[n] for n in ARM])
    err = []
    for bits in (10, 16):
        e = []
        for _ in range(2000):
            pose = base + rng.uniform(-0.1, 0.1, 5)
            real = np.radians(through_pwm(np.degrees(pose) + 90, bits) - 90)
            e.append(robot.tool.fk(dict(zip(ARM, real)))[:3, 3] - robot.tool.fk(dict(zip(ARM, pose)))[:3, 3])
        e = np.array(e) * 1e3
        err.append(e)
        print(f"{bits} bit: mean {np.round(e.mean(0), 2)} mm, sigma {np.round(e.std(0), 2)} mm, "
              f"95 % of |error| below {np.percentile(np.linalg.norm(e, axis=1), 95):.2f} mm")


def grasp_pose(robot, cfg, r=0.23, z=0.03):
    """Fingers straight down above the table at distance r, found with the planner of the repo."""
    from arm_ibvs.planner import plan_line
    q = dict(zip(ARM, cfg["search_pose"]))
    p = robot.tool.fk(q)[:3, 3]
    path, _ = plan_line(robot.tool, q, IBVS, np.array([r, 0, z]) - p, float(np.linalg.norm(np.array([r, 0, z]) - p)),
                        robot.limits)
    return path[-1]


def show_frames():
    robot, cfg = Robot(), settings()
    q = dict(zip(ARM, cfg["search_pose"]))
    c, t = robot.cam.fk(q), robot.tool.fk(q)
    print("camera in link5:", np.round((np.linalg.inv(t) @ c), 3).tolist())
    print(f"search: tool z tilt from vertical {math.degrees(math.acos(-t[2, 2])):.1f} deg, camera height {c[2, 3] * 1e3:.0f} mm, "
          f"tool height {t[2, 3] * 1e3:.0f} mm")
    print("rotation error of base->optical:", f"{np.abs(c[:3, :3] @ c[:3, :3].T - np.eye(3)).max():.1e}")
    expected, seen = taught_point(cfg)
    print("object on the gripper axis, optical frame (mm): URDF", np.round(expected * 1e3, 1), " taught pixel", np.round(seen * 1e3, 1))
    gap = expected - seen
    print(f"gap x {gap[0] * 1e3:+.1f} mm, y {gap[1] * 1e3:+.1f} mm; as angles {math.degrees(math.atan(gap[0] / seen[2])):+.1f}, "
          f"{math.degrees(math.atan(expected[1] / seen[2]) - math.atan(seen[1] / seen[2])):+.1f} deg; "
          f"URDF expects pixel offset ({expected[0] / seen[2] * F_TRUE:.0f}, {expected[1] / seen[2] * F_TRUE:.0f})")


def show_focal():
    robot, cfg = Robot(), settings()
    q = dict(zip(ARM, cfg["search_pose"]))
    cam = robot.cam.fk(q)
    print("depth of the table point seen at three pixels, search pose (mm)")
    for uv in ((320, 240), (405.7, 335.4), (320, 100)):
        z = [plane_depth(cam, uv, f, 0.02) * 1e3 for f in (F_TRUE, F_REPO)]
        print(f"  {uv}: f 764 -> {z[0]:.1f}, f 600 -> {z[1]:.1f} ({(z[1] / z[0] - 1) * 100:+.1f} %)")
    m = matched_robot(cfg)
    target = np.array([0.235, 0.02, 0.02])
    for f in (F_TRUE, F_REPO):
        r = pick(m, cfg, target, f_model=f, bits=0, noise_px=0.0)
        if not r["ok"]:
            print(f"f {f:.0f}: no end after {r['t']:.0f} s, e = {np.round(r['trace'][-1], 4)}")
            continue
        e = r["error"] * 1e3
        print(f"f {f:.0f}: align {r['t_align']:.1f} s, total {r['t']:.1f} s, reach {r['reach'] * 1e3:.0f} mm, "
              f"error x {e[0]:+.1f} y {e[1]:+.1f} mm, tips {r['tool'][2, 3] * 1e3:.0f} mm above the table")


def show_grasp(trials=10):
    cfg = settings()
    m = matched_robot(cfg)
    cases = (("repo: f 600, 10 bit PWM, sag 2 deg", dict(f_model=F_REPO, sag=math.radians(2))),
             ("f 764, 10 bit, sag 2 deg", dict(sag=math.radians(2))),
             ("f 764, 16 bit, sag 2 deg", dict(sag=math.radians(2), bits=16)),
             ("f 764, 16 bit, no sag", dict(bits=16)),
             ("f 764, 16 bit, no Servo", dict(bits=16, through_servo=False, jog_scale=1.0)))
    rng = np.random.default_rng(1)
    spots = [(rng.uniform(0.215, 0.25), rng.uniform(-0.04, 0.04), 0.02) for _ in range(trials)]
    print(f"{'case':38s} ok   t (s)  radial (mm)   sideways (mm)  tips (mm)")
    for name, kw in cases:
        rs = [pick(m, cfg, p, seed=i, **kw) for i, p in enumerate(spots)]
        good = [(r, p) for r, p in zip(rs, spots) if r["ok"]]
        if not good:
            print(f"{name:38s} 0/{trials}")
            continue
        rad, side, tips, t = [], [], [], []
        for r, p in good:
            a = math.atan2(p[1], p[0])
            rad.append(r["error"][0] * math.cos(a) + r["error"][1] * math.sin(a))
            side.append(-r["error"][0] * math.sin(a) + r["error"][1] * math.cos(a))
            tips.append(r["tool"][2, 3])
            t.append(r["t"])
        f = lambda v: f"{np.mean(v) * 1e3:+5.1f} ± {np.std(v) * 1e3:4.1f}"        # noqa: E731
        print(f"{name:38s} {len(good)}/{trials} {np.mean(t):5.1f}  {f(rad)}  {f(side)}  {f(tips)}")


def show_gain():
    """ALIGN + APPROACH for an object 0.25 m away and 5 cm to the side, against jog_scale."""
    cfg = settings()
    m = matched_robot(cfg)
    print("jog_scale  delay comp.   ALIGN+APPROACH   overshoot of x")
    for scale, comp in ((3.5, False), (7, False), (14, False), (3.5, True), (14, True)):
        r = pick(m, cfg, (0.245, 0.05, 0.02), bits=16, noise_px=0.0, jog_scale=scale, compensate=comp, reach=False)
        ex = r["trace"][:, 1]
        over = max(0.0, (-ex * np.sign(ex[0])).max()) / abs(ex[0])
        print(f"{scale:6.1f}     {'yes' if comp else 'no ':3s}          {r['t']:5.2f} s          {over * 100:5.1f} %")


def show_range():
    """Where the loop still ends when the object moves along x."""
    cfg = settings()
    m = matched_robot(cfg)
    print("distance  result      joint5 to its limit   tilt of the fingers")
    for r0 in (0.17, 0.19, 0.21, 0.23, 0.25, 0.27, 0.29):
        r = pick(m, cfg, (r0, 0.0, 0.02), bits=16, noise_px=0.0, seconds=25, reach=False)
        t = m.tool.fk(dict(zip(ARM, r["q"])))
        print(f"  {r0:.2f} m  {'%.1f s' % r['t'] if r['ok'] else 'never':10s}  "
              f"{math.degrees(m.limits['joint5'][1] - r['q'][4]):6.1f} deg          {math.degrees(math.acos(-t[2, 2])):5.1f} deg")


def show_singular():
    """Singular values of W L J (4 joints, joint4 locked) and what the damping leaves of them."""
    from arm_ibvs.ibvs import interaction_matrix
    cfg, robot = settings(), Robot()
    x, y = np.array(cfg["target_offset_px"]) / F_TRUE
    near = grasp_pose(robot, cfg, 0.23, 0.13)
    for name, q, z in (("search", dict(zip(ARM, cfg["search_pose"])), 0.2035), ("pre-grasp", near, cfg["grasp_depth"])):
        sv = np.linalg.svd(interaction_matrix(x, y, z) @ robot.cam.jacobian(q, IBVS, frame="tip"), compute_uv=False)
        print(f"  {name:10s} sigma {np.round(sv, 3)}  kept after damping {np.round(sv ** 2 / (sv ** 2 + cfg['damping'] ** 2), 3)}")


# ---------------------------------------------------------------------------- hand-eye with this arm
# --8<-- [start:handeye]
def board_views(robot, board, n, rng, wrist=True, spread=0.35):
    """Joint vectors near the search pose that keep the board centre inside the picture at 0.12-0.35 m."""
    out, q0 = [], np.array(settings()["search_pose"])
    while len(out) < n:
        q = q0 + rng.uniform(-spread, spread, 5) * [1, 1, 1, 3 if wrist else 0, 1]
        if not all(lo < x < hi for x, (lo, hi) in zip(q, (robot.limits[j] for j in ARM))):
            continue
        uv, z = robot.pixel(q, board[:3, 3])
        if 0.12 < z < 0.35 and 80 < uv[0] < 560 and 80 < uv[1] < 400:
            out.append(q)
    return out


def calibrate(robot, n=15, seed=0, wrist=True, bits=16, sag=0.0, sigma=(math.radians(0.3), 0.001)):
    """AX = XB on the arm of the repo. A comes from the commanded joints, the camera sees the real ones.

    Returns the error of the camera pose on link5 (deg, mm)."""
    import handeye_axxb as he
    rng = np.random.default_rng(seed)
    board = he.make(he.rot_exp(np.array([math.pi, 0, 0])), [0.24, 0.0, 0.0])
    x_true = np.linalg.inv(robot.tool.fk(dict.fromkeys(ARM, 0.0))) @ robot.true_camera(np.zeros(5))
    hands, cams = [], []
    for q in board_views(robot, board, n, rng, wrist):
        real = np.radians(through_pwm(np.degrees(q) + 90, bits) - 90) + [0, sag, 0, 0, 0]
        hands.append(robot.tool.fk(dict(zip(ARM, q))))
        noise = he.make(he.rot_exp(rng.normal(0, sigma[0], 3)), rng.normal(0, sigma[1], 3))
        cams.append(np.linalg.inv(robot.true_camera(real)) @ board @ noise)
    x = he.park_martin(he.motion_pairs(hands, cams))
    return he.error(x, x_true)
# --8<-- [end:handeye]


def show_handeye(trials=30):
    robot = matched_robot(settings())
    print("error of the camera pose, median of", trials, "trials with 15 views, 0.3 deg and 1 mm of board noise")
    for name, kw in (("16 bit PWM, no sag, joint4 turns", {}), ("same, joint4 locked at 0", {"wrist": False}),
                     ("10 bit PWM", {"bits": 10}), ("10 bit PWM, sag 2 deg", {"bits": 10, "sag": math.radians(2)}),
                     ("16 bit PWM, sag 2 deg", {"sag": math.radians(2)}), ("16 bit PWM, 30 views", {"n": 30})):
        e = np.array([calibrate(robot, seed=k, **kw) for k in range(trials)])
        m = np.median(e, axis=0)
        print(f"  {name:36s} {m[0]:6.2f} deg {m[1]:7.1f} mm")


PARTS = {"servo": show_servo, "budget": show_budget, "pwm": show_pwm, "frames": show_frames, "focal": show_focal,
         "singular": show_singular, "range": show_range, "gain": show_gain, "grasp": show_grasp, "handeye": show_handeye}


def main(argv):
    for name in argv or PARTS:
        print(f"=== {name}")
        PARTS[name]()


if __name__ == "__main__":
    main(sys.argv[1:])
