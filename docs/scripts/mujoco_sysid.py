"""Sim-to-real: identify joint friction and inertia, latency, sensor noise; randomise the rest.

No hardware here: every "robot" below is a MuJoCo model whose parameters the fit is not told, with the
encoder, the 50 Hz loop and the units of repo A. Replace record() by a log of your own robot.
Needs numpy and mujoco (tested with 3.17.0 and 4.2.0); no ROS. Units: SI, duty in [-1, 1].
Usage: python3 mujoco_sysid.py [hand scale fit delay allan stale random heading]
"""
import copy
import math
import sys

import mujoco
import numpy as np
from mujoco import rollout

TICK = 2 * math.pi / 800                    # rad per encoder edge, repo A: ENCODER_TICKS_PER_REV
LOOP = 0.02                                 # s, repo A: CONTROL_LOOP_HZ = 50
WHEEL = 7.6e-5                              # kg.m^2, wheel link of repo A (URDF): known, not fitted
NAMES = ("k", "damping", "frictionloss", "armature", "delay")
TRUE = dict(k=0.45, damping=0.021, frictionloss=0.055, armature=0.0021, delay=0.034)


# --8<-- [start:plant]
def plant(p, added=0.0, h=0.001):
    """Lifted wheel on a motor: gear k (N.m per unit duty) + the three joint parameters."""
    j = WHEEL + added
    return mujoco.MjModel.from_xml_string(f"""<mujoco>
      <option timestep="{h}" integrator="implicitfast" gravity="0 0 0"/>
      <worldbody><body><joint name="w" axis="0 1 0" armature="{p['armature']}" damping="{p['damping']}"
        frictionloss="{p['frictionloss']}"/><inertial pos="0 0 0" mass="0.05" diaginertia="{j} {j} {j}"/></body></worldbody>
      <actuator><motor joint="w" gear="{p['k']}"/></actuator></mujoco>""")


def held(duty, delay, h):
    """The duty sequence (one value per LOOP) as seen by the motor `delay` seconds later, averaged over each step."""
    edges = np.arange(len(duty) + 1) * LOOP
    area = np.concatenate([[0], np.cumsum(duty) * LOOP])               # integral of the command
    t = np.arange(round(len(duty) * LOOP / h) + 1) * h - delay
    return np.diff(np.interp(t, edges, area)) / h                      # smooth in `delay`: needed for the fit


def angle(p, duty, added=0.0, h=0.001):
    """Wheel angle (rad) at the end of every LOOP."""
    m = plant(p, added, h)
    d = mujoco.MjData(m)
    start = np.zeros(mujoco.mj_stateSize(m, mujoco.mjtState.mjSTATE_FULLPHYSICS))
    states, _ = rollout.rollout(m, d, start, held(duty, p["delay"], h)[None, :, None])
    every = round(LOOP / h)
    return states[0, every - 1::every, 1]                              # columns: time, qpos, qvel, ...


def record(duty, p=TRUE, added=0.0):
    """What the ESP32 would log: whole encoder ticks."""
    return np.floor(angle(p, duty, added) / TICK)
# --8<-- [end:plant]


def staircase(levels=(0.4, 0.7, 1.0, 0.0, -0.5, -0.9, 0.0), seconds=0.6):
    return np.repeat(levels, round(seconds / LOOP)).astype(float)


# --8<-- [start:hand]
def by_hand(k, levels=(0.3, 0.5, 0.7, 0.9), p=TRUE):
    """Three experiments, no optimiser. k comes from a spring scale: k = F * r / duty at stall."""
    speed = []
    for u in levels:                                                   # 1. steady speed at a few duties
        ticks = record(np.full(150, u), p)
        speed.append((ticks[-1] - ticks[-51]) * TICK / (50 * LOOP))
    slope, offset = np.polyfit(speed, k * np.array(levels), 1)         # k u = b w + f
    duty = np.concatenate([np.full(100, 1.0), np.zeros(100)])          # 2. cut the power, watch it coast
    ticks = record(duty, p) * TICK
    w0 = (ticks[99] - ticks[89]) / (10 * LOOP)
    turned = ticks[-1] - ticks[99] - w0 * p["delay"]                   # angle after the power really went off
    # J dw/dt = -b w - f  integrated until standstill: J w0 = b * turned + f * t_stop, t_stop from the closed form
    lo, hi = 1e-6, 1.0
    for _ in range(60):
        inertia = (lo + hi) / 2
        t_stop = inertia / slope * math.log(1 + slope * w0 / offset)
        lo, hi = (inertia, hi) if slope * turned + offset * t_stop > inertia * w0 else (lo, inertia)
    return dict(damping=slope, frictionloss=offset, armature=inertia - WHEEL)
# --8<-- [end:hand]


# --8<-- [start:fit]
def sensitivities(p, logs, names):
    """d(angle)/d(log parameter), stacked over all experiments; rows: samples, columns: parameters."""
    columns = []
    for n in names:
        up, down = (dict(p, **{n: p[n] * math.exp(s)}) for s in (1e-3, -1e-3))
        columns.append(np.concatenate([(angle(up, u, a) - angle(down, u, a)) / 2e-3 for u, _, a in logs]))
    return np.stack(columns, 1)


def fit(logs, start, names=NAMES, rounds=30):
    """Levenberg-Marquardt on log parameters. logs: [(duty, ticks, added inertia)]. Returns (p, relative sigma, rms)."""
    p, lam = dict(start), 1e-2
    measured = np.concatenate([(t + 0.5) * TICK for _, t, _ in logs])          # centre of the tick, not its edge
    error = lambda q: measured - np.concatenate([angle(q, u, a) for u, _, a in logs])
    r = error(p)
    for _ in range(rounds):
        s = sensitivities(p, logs, names)
        a, g = s.T @ s, s.T @ r
        step = np.linalg.solve(a + lam * np.diag(np.diag(a)) + 1e-12 * np.eye(len(names)), g)
        trial = p | {n: p[n] * math.exp(np.clip(d, -1, 1)) for n, d in zip(names, step)}
        new = error(trial)
        if new @ new < r @ r:
            p, r, lam = trial, new, lam / 5
            if np.abs(step).max() < 1e-5:
                break
        else:
            lam *= 5
    s = sensitivities(p, logs, names)
    noise = r @ r / (len(r) - len(names))
    return p, dict(zip(names, np.sqrt(noise * np.diag(np.linalg.pinv(s.T @ s))))), math.sqrt(np.mean(r**2))
# --8<-- [end:fit]


# --8<-- [start:delay]
def correlation_delay(command, response, dt):
    """Lag (s) of the best correlation between a command and the measured speed, parabola through the peak."""
    c, r = command - command.mean(), response - response.mean()
    lags = np.arange(0, 40)
    score = np.array([c[:len(c) - k] @ r[k:] for k in lags])
    k = int(np.argmax(score))
    a, b, e = score[max(k - 1, 0)], score[k], score[k + 1]
    return (k + 0.5 * (a - e) / (a - 2 * b + e)) * dt


def delayed_model(p, h=0.001, reserve=0.2):
    """The identified latency written into the model: MuJoCo keeps the history buffer itself."""
    spec = mujoco.MjSpec()
    spec.option.timestep, spec.option.integrator = h, mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    body = spec.worldbody.add_body()
    body.mass, body.inertia, body.explicitinertial = 0.05, [WHEEL] * 3, True
    body.add_joint(name="w", axis=[0, 1, 0], armature=p["armature"], damping=[p["damping"], 0, 0],
                   frictionloss=p["frictionloss"])
    motor = spec.add_actuator(target="w", trntype=mujoco.mjtTrn.mjTRN_JOINT, gear=[p["k"], 0, 0, 0, 0, 0])
    steps = round(p["delay"] / h)                                       # the buffer is read once per step anyway
    motor.delay, motor.nsample = (steps - 0.5) * h, math.ceil(reserve / h)       # half a step: safe from rounding
    return spec.compile()
# --8<-- [end:delay]


# --8<-- [start:allan]
def imu_noise(n, dt, white, walk, rng):
    """Rate noise: white density (rad/s/sqrt(Hz)) + bias random walk (rad/s/sqrt(s))."""
    bias = np.cumsum(walk * math.sqrt(dt) * rng.standard_normal(n))
    return bias + white / math.sqrt(dt) * rng.standard_normal(n)


def allan(rate, dt, points=30):
    """Overlapping Allan deviation. Returns (tau, sigma)."""
    theta = np.concatenate([[0], np.cumsum(rate) * dt])                 # the integral does all averages at once
    sizes = np.unique(np.logspace(0, math.log10(len(rate) / 10), points).astype(int))
    sigma = []
    for k in sizes:
        second = theta[2 * k:] - 2 * theta[k:-k] + theta[:-2 * k]
        sigma.append(math.sqrt(np.mean(second**2) / 2) / (k * dt))
    return sizes * dt, np.array(sigma)


def fit_allan(tau, sigma):
    """sigma^2 = N^2 / tau + K^2 tau / 3 by weighted least squares. Returns (N, K)."""
    w = 1 / np.sqrt(tau)                                                # long averages: few samples, little trust
    a = np.stack([1 / tau, tau / 3], 1) / sigma[:, None]**2
    n2, k2 = np.linalg.lstsq(a * w[:, None], w, rcond=None)[0]
    return math.sqrt(max(n2, 0)), math.sqrt(max(k2, 0))


class NoisyImu:
    """Drop-in for the bridge: call once per IMU message with the clean gyro and accelerometer readings."""

    def __init__(self, dt, gyro=(1.5e-4, 3e-5), accel=(2e-3, 3e-4), seed=0):
        self.rng, self.dt, self.gyro, self.accel = np.random.default_rng(seed), dt, gyro, accel
        self.bias = np.zeros(6)

    def __call__(self, clean_gyro, clean_accel):
        white = np.repeat([self.gyro[0], self.accel[0]], 3) / math.sqrt(self.dt)
        walk = np.repeat([self.gyro[1], self.accel[1]], 3) * math.sqrt(self.dt)
        self.bias += walk * self.rng.standard_normal(6)
        out = np.concatenate([clean_gyro, clean_accel]) + self.bias + white * self.rng.standard_normal(6)
        return out[:3], out[3:]
# --8<-- [end:allan]


# --8<-- [start:random]
def randomize(nominal, rng, mass=0.15, com=0.01, friction=0.3, joint=0.4, latency=(0.02, 0.12)):
    """A perturbed copy of a compiled model. mass, friction, joint: relative; com: m; latency: s."""
    m = copy.deepcopy(nominal)
    scale = rng.uniform(1 - mass, 1 + mass, m.nbody)
    m.body_mass[:] *= scale
    m.body_inertia[:] *= scale[:, None]                                 # same shape, other density: stays valid
    m.body_ipos[1:] += rng.uniform(-com, com, (m.nbody - 1, 3)) * (m.body_mass[1:, None] > 0.2)
    m.geom_friction[:, 0] *= rng.uniform(1 - friction, 1 + friction)    # one floor, one draw for all geoms
    for field in (m.dof_damping, m.dof_frictionloss, m.dof_armature):
        field[:] *= rng.uniform(1 - joint, 1 + joint, m.nv)
    if m.nu and m.actuator_delay.any():
        m.actuator_delay[:] = rng.uniform(*latency)
    if m.nlight:
        m.light_pos[:] += rng.uniform(-0.5, 0.5, m.light_pos.shape)
        m.light_diffuse[:] *= rng.uniform(0.5, 1.3)
    m.geom_rgba[:, :3] = np.clip(m.geom_rgba[:, :3] + rng.uniform(-0.15, 0.15, (m.ngeom, 3)), 0, 1)
    m.cam_fovy[:] *= rng.uniform(0.97, 1.03)
    mujoco.mj_setConst(m, mujoco.MjData(m))                             # recompute everything derived from masses
    return m
# --8<-- [end:random]


# --8<-- [start:heading]
def heading_model(latency, inertia=0.0146, kv=0.4, torque=0.25):
    """Repo A turning on the spot, seen from the laptop: yaw joint, wheel speed loop, Wi-Fi latency."""
    m = mujoco.MjModel.from_xml_string(f"""<mujoco><option timestep="0.002" integrator="implicitfast"/>
      <worldbody><body><joint name="yaw" axis="0 0 1" damping="0.01" frictionloss="0.01"/>
        <inertial pos="0 0 0" mass="1.234" diaginertia="{inertia} {inertia} {inertia}"/></body></worldbody>
      <actuator><velocity joint="yaw" kv="{kv}" ctrlrange="-3 3" forcerange="-{torque} {torque}"
        delay="{max(latency, 0.002)}" nsample="150"/></actuator></mujoco>""")
    return m


def heading_cost(m, kp, target=1.0, seconds=3.0, rate=25):
    """Integral of time x |error| (rad s^2) and overshoot (rad) for w_cmd = kp (target - yaw) sent at `rate` Hz."""
    d, cost, peak, n = mujoco.MjData(m), 0.0, 0.0, round(1 / rate / m.opt.timestep)
    for _ in range(round(seconds * rate)):
        d.ctrl[0] = np.clip(kp * (target - d.qpos[0]), -3, 3)
        mujoco.mj_step(m, d, n)
        cost += d.time * abs(target - d.qpos[0]) / rate
        peak = max(peak, d.qpos[0] - target)
    return cost, peak


def largest_stable_gain(latency, rate=25, inertia=0.0146, kv=0.4, damping=0.01):
    """kp at which the phase reaches -180 deg: integrator + dead time + hold (half a period) + speed loop lag."""
    lag, dead, lo, hi = inertia / (kv + damping), latency + 0.5 / rate, 0.0, 1e3
    for _ in range(60):
        w = (lo + hi) / 2
        lo, hi = (w, hi) if w * dead + math.atan(w * lag) < math.pi / 2 else (lo, w)
    return w * math.hypot(1, w * lag) * (kv + damping) / kv


def tune(models, gains):
    """The gain with the smallest mean cost over all models."""
    return min(gains, key=lambda kp: np.mean([heading_cost(m, kp)[0] for m in models]))
# --8<-- [end:heading]


# ---------------------------------------------------------------- demo
def table(p, sigma=None):
    for n in NAMES:
        if n in p:
            extra = f"  +- {100 * sigma[n]:.2f} %" if sigma else ""
            print(f"  {n:13s} true {TRUE[n]:.5f}  found {p[n]:.5f}  ({100 * (p[n] / TRUE[n] - 1):+.1f} %){extra}")


def show_hand():
    print("three experiments by hand, k known from a spring scale:")
    table(by_hand(TRUE["k"]))


START = dict(k=0.8, damping=0.01, frictionloss=0.02, armature=0.006, delay=0.01)


def show_scale():
    duty = staircase()
    for extra in ((0.0,), (0.0, 0.002)):
        logs = [(duty, record(duty, added=a), a) for a in extra]
        s = sensitivities(TRUE, logs, NAMES)
        u, sv, vt = np.linalg.svd(s / np.linalg.norm(s, axis=0))
        print(f"added inertia {extra}: singular values {np.round(sv, 4)}, weakest direction {np.round(vt[-1], 2)}")
    twice = {n: TRUE[n] * (2 if n != "delay" else 1) for n in NAMES}
    twice["armature"] = 2 * (TRUE["armature"] + WHEEL) - WHEEL
    print("all of k, b, f, J doubled: largest change of the angle", np.abs(angle(TRUE, duty) - angle(twice, duty)).max(), "rad")


def two_logs():
    duty = staircase()
    return [(duty, record(duty, added=a), a) for a in (0.0, 0.002)]


def show_fit():
    p, sigma, rms = fit(two_logs(), START)
    print(f"two logs of {len(staircase()) * LOOP:.1f} s, one with a 0.002 kg.m^2 disk; rms error {rms / TICK:.2f} tick")
    table(p, sigma)
    fresh = np.repeat([0.25, -0.6, 0.85, 0.35, 0.0], 25).astype(float)
    for name, q in (("start values", START), ("fitted", p)):
        e = (angle(q, fresh) - (record(fresh) + 0.5) * TICK) / TICK
        print(f"  validation on a log the fit never saw, {name}: rms {np.sqrt(np.mean(e**2)):.2f} ticks")


def show_delay():
    rng = np.random.default_rng(1)
    duty = np.repeat(rng.choice([-0.8, 0.8], 60), 6)                     # random square wave, 7 s
    w = np.diff(record(duty), prepend=0) * TICK / LOOP
    j = TRUE["armature"] + WHEEL
    print(f"true delay {TRUE['delay'] * 1e3:.0f} ms, J/b = {j / TRUE['damping'] * 1e3:.0f} ms: "
          f"cross-correlation says {correlation_delay(duty, w, LOOP) * 1e3:.0f} ms")
    model_w = np.diff(angle(dict(TRUE, delay=0.0), duty), prepend=0) / LOOP
    print(f"correlating with the delay-free model instead: {correlation_delay(model_w, w, LOOP) * 1e3:.1f} ms")
    m, d = delayed_model(TRUE), None
    d = mujoco.MjData(m)
    out = []
    for u in duty:
        d.ctrl[0] = u
        mujoco.mj_step(m, d, round(LOOP / m.opt.timestep))
        out.append(d.qpos[0])
    print(f"actuator delay={TRUE['delay']} nsample={m.actuator_history[0][0]}: "
          f"largest difference to the fitted model {np.abs(out - angle(TRUE, duty)).max():.1e} rad")


def show_allan():
    white, walk, dt = 1.5e-4, 3e-5, 0.01
    rate = imu_noise(360_000, dt, white, walk, np.random.default_rng(0))
    tau, sigma = allan(rate, dt)
    print(f"1 h at 100 Hz: N {white:.2e}, K {walk:.2e} -> fitted N %.2e, K %.2e" % fit_allan(tau, sigma))
    for t in (0.1, 1, 8.7, 100):
        k = np.argmin(abs(np.log(tau / t)))
        print(f"  tau {tau[k]:7.2f} s: {sigma[k]:.2e}  theory {math.sqrt(white**2 / tau[k] + walk**2 * tau[k] / 3):.2e}")
    print(f"  minimum at tau = sqrt(3) N / K = {math.sqrt(3) * white / walk:.1f} s")
    drift = [np.sum(imu_noise(6000, dt, white, walk, np.random.default_rng(s))) * dt for s in range(400)]
    theory = math.sqrt(white**2 * 60 + walk**2 * 60**3 / 3)
    print(f"  heading error after 60 s: {np.std(drift):.4f} rad, theory {theory:.4f} rad")


def show_stale():
    for update in (False, True):
        m = mujoco.MjModel.from_xml_string("""<mujoco><worldbody><geom type="plane" size="1 1 1" condim="1"/>
          <body pos="0 0 0.05"><freejoint/><geom size="0.05" mass="0.1" condim="1"/></body></worldbody></mujoco>""")
        m.body_mass[1] *= 10
        m.body_inertia[1] *= 10
        if update:
            mujoco.mj_setConst(m, mujoco.MjData(m))
        d = mujoco.MjData(m)
        while d.time < 2:
            mujoco.mj_step(m, d)
        print(f"mass x 10, mj_setConst {update}: rests {(0.05 - d.qpos[2]) * 1e6:.0f} um deep")


def show_random():
    from mujoco_ros2_bridge_template import DEMO, check
    m0, rng, ends = mujoco.MjModel.from_xml_string(DEMO), np.random.default_rng(0), []
    for _ in range(20):
        _, truth, _, _, _ = check(3.0, camera=False, model=randomize(m0, rng))
        ends.append(truth)
    ends = np.array(ends)
    print("20 random robots, same /cmd_vel for 3 s: mean", np.round(ends.mean(0), 3), " std", np.round(ends.std(0), 3))


def show_heading():
    gains, rng = np.arange(1, 13, 0.5), np.random.default_rng(3)
    ideal = [heading_model(0.0)]
    random = [heading_model(rng.uniform(0.02, 0.2), 0.0146 * rng.uniform(0.8, 1.2)) for _ in range(12)]
    kp0, kp1 = tune(ideal, gains), tune(random, gains)
    print(f"gain tuned on the ideal model {kp0}, on 12 randomised models {kp1}")
    for latency in (0.0, 0.05, 0.12, 0.18):
        (c0, o0), (c1, o1) = (heading_cost(heading_model(latency), kp) for kp in (kp0, kp1))
        print(f"  latency {latency * 1e3:3.0f} ms, unstable above kp {largest_stable_gain(latency):4.1f}: ideal gain cost {c0:.3f}, overshoot {math.degrees(o0):5.1f} deg | "
              f"randomised gain cost {c1:.3f}, overshoot {math.degrees(o1):4.1f} deg")


PARTS = {"hand": show_hand, "scale": show_scale, "fit": show_fit, "delay": show_delay, "allan": show_allan,
         "stale": show_stale, "random": show_random, "heading": show_heading}

if __name__ == "__main__":
    for name in sys.argv[1:] or PARTS:
        print(f"== {name}")
        PARTS[name]()
