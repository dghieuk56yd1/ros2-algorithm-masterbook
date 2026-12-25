"""Small MuJoCo experiments behind the contact chapter: coordinates, integrators, soft contacts,
solvers, friction cones, gripper slip, skid-steer and Mecanum wheels.

Needs numpy and mujoco (tested with 3.17.0 and 4.2.0); no ROS. Units: m, rad, kg, N, N.m, s.
Usage: python3 mujoco_contact_lab.py [part ...]
"""
import math
import sys
import time

import mujoco
import numpy as np

G = 9.81


def model(xml):
    m = mujoco.MjModel.from_xml_string(xml)
    return m, mujoco.MjData(m)


# --8<-- [start:maximal]
def pendulum_maximal(h, seconds, beta=0.0, length=1.0):
    """Point mass on a rod, simulated with x, y and one constraint. Returns the final rod length (m)."""
    p, v = np.array([length, 0.0]), np.zeros(2)
    for _ in range(int(round(seconds / h))):
        c = (p @ p - length ** 2) / 2                      # constraint error
        jac = p                                            # dc/dp
        a = np.array([0.0, -G])
        # J v_next = -beta/h c   (beta = 0: velocity only, beta > 0: Baumgarte)
        lam = -(jac @ (v + h * a) + beta / h * c) / (jac @ jac)
        v = v + h * a + jac * lam
        p = p + h * v
    return float(np.linalg.norm(p))


def pendulum_generalized(h, seconds, length=1.0):
    m, d = model(f'<mujoco><option timestep="{h}"/><worldbody><body><joint axis="0 1 0"/>'
                 f'<geom size="0.01" pos="{length} 0 0"/></body></worldbody></mujoco>')
    for _ in range(int(round(seconds / h))):
        mujoco.mj_step(m, d)
    mujoco.mj_kinematics(m, d)
    return float(np.linalg.norm(d.geom_xpos[0]))
# --8<-- [end:maximal]


# --8<-- [start:integrators]
INTEGRATORS = ("Euler", "implicitfast", "implicit", "RK4", "discrete")


def servo(integrator, h, kp=0.0, kv=0.0, damping=0.0, inertia=1e-4):
    """One link of small inertia (kg.m^2) held by a position servo, no gravity."""
    return model(f'<mujoco><option timestep="{h}" integrator="{integrator}" gravity="0 0 0"/><worldbody><body>'
                 f'<joint name="j" axis="0 0 1" damping="{damping}"/><inertial pos="0 0 0" mass="0.05" '
                 f'diaginertia="{inertia} {inertia} {inertia}"/></body></worldbody>'
                 f'<actuator><position joint="j" kp="{kp}" kv="{kv}"/></actuator></mujoco>')


def stable(integrator, h, **gains):
    m, d = servo(integrator, h, **gains)
    d.qpos[0], d.qvel[0] = 0.1, 0.1
    for _ in range(2000):
        mujoco.mj_step(m, d)
        if not (abs(d.qpos[0]) < 1e3 and abs(d.qvel[0]) < 1e3):          # also catches nan
            return False
    return d.warning[mujoco.mjtWarning.mjWARN_BADQACC].number == 0


def largest_stable_step(integrator, **gains):
    """Bisection on the time step (s), between 10 us and 1 s."""
    low, high = 1e-5, 1.0
    if stable(integrator, high, **gains):
        return math.inf
    while high / low > 1.01:
        mid = math.sqrt(low * high)
        low, high = (mid, high) if stable(integrator, mid, **gains) else (low, mid)
    return low


def energy_drift(integrator, h, seconds=10.0):
    """Relative energy error of a frictionless double pendulum."""
    m, d = model(f'<mujoco><option timestep="{h}" integrator="{integrator}"><flag energy="enable"/></option><worldbody>'
                 '<body><joint axis="0 1 0"/><geom type="capsule" size="0.02" fromto="0 0 0 0.3 0 0"/>'
                 '<body pos="0.3 0 0"><joint axis="0 1 0"/><geom type="capsule" size="0.02" fromto="0 0 0 0.3 0 0"/>'
                 "</body></body></worldbody></mujoco>")
    mujoco.mj_forward(m, d)
    e0 = float(d.energy.sum())
    swing = 0.0
    while d.time < seconds:
        mujoco.mj_step(m, d)
        swing = max(swing, abs(float(d.energy[1])))
    mujoco.mj_forward(m, d)
    return (float(d.energy.sum()) - e0) / swing
# --8<-- [end:integrators]


# --8<-- [start:impedance]
def impedance(r, d0=0.9, dw=0.95, width=0.001, midpoint=0.5, power=2):
    """solimp: constraint impedance d(r) in (0, 1) at violation r (m)."""
    x = min(abs(r) / width, 1.0)
    if x <= midpoint:
        y = x ** power / midpoint ** (power - 1)
    else:
        y = 1 - (1 - x) ** power / (1 - midpoint) ** (power - 1)
    return d0 + y * (dw - d0)


def spring_damper(solref, r, dw=0.95, **solimp):
    """solref -> stiffness k (1/s^2) and damping b (1/s) of the reference acceleration -b v - k r."""
    d = impedance(r, dw=dw, **solimp)
    if solref[0] > 0:
        timeconst, dampratio = solref
        return d / (dw * timeconst * dampratio) ** 2, 2 / (dw * timeconst)
    return -solref[0] * d / dw ** 2, -solref[1] / dw


def rest_penetration(solref=(0.02, 1.0), load=G, **solimp):
    """Fixed point of d k r = (1 - d) a_u: depth (m) at which a free body with acceleration `load` rests."""
    r = 0.0
    for _ in range(100):
        d = impedance(r, **solimp)
        r = (1 - d) / d * load / spring_damper(solref, r, **solimp)[0]
    return r
# --8<-- [end:impedance]


def ball_on_plane(solref="0.02 1", solimp="0.9 0.95 0.001 0.5 2", height=0.05, h=0.0005, seconds=1.0, condim=1, **option):
    opts = " ".join(f'{k}="{v}"' for k, v in option.items())
    m, d = model(f'<mujoco><option timestep="{h}" {opts}/><default><geom condim="{condim}" solref="{solref}" solimp="{solimp}"/></default>'
                 f'<worldbody><geom type="plane" size="1 1 0.1"/><body pos="0 0 {height}"><freejoint/>'
                 '<geom size="0.05" mass="0.1"/></body></worldbody></mujoco>')
    z = []
    while d.time < seconds:
        mujoco.mj_step(m, d)
        z.append(float(d.qpos[2]) - 0.05)
    return np.array(z)


def bounce_height(solref, drop=0.2):
    """Height ratio of the first rebound of a ball dropped from `drop` metres."""
    z = ball_on_plane(solref, height=0.05 + drop, h=0.0002)
    hit = int(np.argmax(z < 0))
    up = hit + int(np.argmax(z[hit:] > 0))
    return float(z[up:].max() / drop) if up > hit else 0.0


# --8<-- [start:solver]
def newton(M, a_u, J, a_ref, R, iterations=50, tolerance=1e-10):
    """min_a 1/2 (a - a_u)' M (a - a_u) + sum_i 1/(2 R_i) min(0, J_i a - aref_i)^2, inequality rows only."""
    a = a_u.copy()

    def slope(x):
        residual = J @ x - a_ref
        f = np.maximum(-residual / R, 0)                   # constraint force, active rows only
        return M @ (x - a_u) - J.T @ f, f, residual < 0

    for k in range(iterations):
        grad, f, active = slope(a)
        if np.linalg.norm(grad) < tolerance:
            break
        H = M + J[active].T @ (J[active] / R[active, None])
        step = -np.linalg.solve(H, grad)
        lo, hi = 0.0, 1.0                                  # exact line search: root of the slope along the step
        while slope(a + hi * step)[0] @ step < 0 and hi < 1e3:
            lo, hi = hi, 2 * hi
        for _ in range(60):
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if slope(a + mid * step)[0] @ step < 0 else (lo, mid)
        a = a + (lo + hi) / 2 * step
    return a, f, k


def pgs(M, a_u, J, a_ref, R, sweeps=100):
    """The dual: min_f>=0 1/2 f' (A + R) f + f' (J a_u - a_ref), one row at a time."""
    A = J @ np.linalg.solve(M, J.T) + np.diag(R)
    b, f = J @ a_u - a_ref, np.zeros(len(R))
    history = []
    for _ in range(sweeps):
        for i in range(len(f)):
            f[i] = max(0.0, f[i] - (A[i] @ f + b[i]) / A[i, i])
        history.append(f.copy())
    return a_u + np.linalg.solve(M, J.T @ f), f, np.array(history)
# --8<-- [end:solver]


STACK = """<mujoco><option solver="Newton" cone="pyramidal" tolerance="0" iterations="50" jacobian="dense"/>
  <worldbody><geom type="plane" size="1 1 0.1"/>
    <body pos="0 0 0.0499"><freejoint/><geom type="box" size="0.05 0.05 0.05" mass="0.5"/></body>
    <body pos="0.01 0 0.1497"><freejoint/><geom type="box" size="0.05 0.05 0.05" mass="5"/></body>
  </worldbody></mujoco>"""


def solver_problem():
    """The exact optimisation problem MuJoCo builds for two stacked boxes, pushed sideways."""
    m, d = model(STACK)
    d.qfrc_applied[6] = 8.0
    mujoco.mj_forward(m, d)
    M = np.zeros((m.nv, m.nv))
    mujoco.mj_fullM(m, d, M)
    J = d.efc_J.reshape(d.nefc, m.nv).copy()
    return M, d.qacc_smooth.copy(), J, d.efc_aref.copy(), d.efc_R.copy(), d.qacc.copy(), d.efc_force.copy()


# --8<-- [start:cone]
def slip_force(cone, angle, mu=0.5, mass=1.0):
    """Smallest horizontal push (in units of mu m g) that moves a ball-footed block, pushed at `angle`."""
    m, d = model(f'<mujoco><option cone="{cone}" impratio="10"/><worldbody><geom type="plane" size="1 1 0.1" friction="{mu}"/>'
                 f'<body pos="0 0 0.05"><joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/>'
                 f'<joint type="slide" axis="0 0 1"/><geom size="0.05" mass="{mass}" friction="{mu}"/></body></worldbody></mujoco>')
    low, high = 0.3, 1.5
    while high - low > 0.002:
        push = (low + high) / 2
        mujoco.mj_resetData(m, d)
        d.qfrc_applied[:2] = push * mu * mass * G * np.array([math.cos(angle), math.sin(angle)])
        while d.time < 1.0:
            mujoco.mj_step(m, d)
        low, high = (low, push) if np.linalg.norm(d.qvel[:2]) > 0.05 else (push, high)
    return (low + high) / 2


def spin_or_roll(condim, kind, seconds=1.0):
    """Speed left (rad/s) after `seconds`: a disc-footed top spinning at 10 rad/s, or a ball rolling at 10 rad/s."""
    # torsional 0.005 m and rolling 0.002 m are lengths
    m, d = model(f'<mujoco><option cone="elliptic" impratio="10"/><default><geom condim="{condim}" friction="1 0.005 0.002"/></default>'
                 '<worldbody><geom type="plane" size="20 20 0.1"/><body pos="0 0 0.05"><freejoint/><geom size="0.05" mass="0.1"/></body>'
                 "</worldbody></mujoco>")
    if kind == "spin":
        d.qvel[5] = 10.0
    else:
        d.qvel[0], d.qvel[4] = 0.5, 10.0
    while d.time < seconds:
        mujoco.mj_step(m, d)
    return float(np.linalg.norm(d.qvel[3:]))
# --8<-- [end:cone]


# --8<-- [start:grip]
def grip(cone="pyramidal", impratio=1, noslip=0, condim=4, solref="0.02 1", d0=0.9, squeeze=4.0, mass=0.05, offset=0.0,
         seconds=1.0, h=0.002):
    """Two round pads squeeze a box with `squeeze` N each. Returns creep (mm/s), tilting (deg/s), us per step."""
    m, d = model(f"""<mujoco><option timestep="{h}" integrator="implicitfast" cone="{cone}" impratio="{impratio}" noslip_iterations="{noslip}"/>
      <default><geom condim="{condim}" friction="1 0.005 0.0001" solref="{solref}" solimp="{d0} 0.95 0.001 0.5 2"/></default>
      <worldbody>
        <body name="l" pos="-0.026 0 0.5"><joint name="l" type="slide" axis="1 0 0" armature="0.05" damping="5"/>
          <geom type="sphere" size="0.006" pos="0 0 0" mass="0.02"/></body>
        <body name="r" pos="0.026 0 0.5"><joint name="r" type="slide" axis="-1 0 0" armature="0.05" damping="5"/>
          <geom type="sphere" size="0.006" pos="0 0 0" mass="0.02"/></body>
        <body name="cube" pos="0 {offset} 0.5"><freejoint/><geom type="box" size="0.02 0.02 0.08" mass="{mass}"/></body>
      </worldbody><actuator><motor joint="l"/><motor joint="r"/></actuator></mujoco>""")
    d.ctrl[:] = squeeze
    m.opt.gravity[2] = 0.0
    while d.time < 0.3:                                    # close the fingers first
        mujoco.mj_step(m, d)
    m.opt.gravity[2] = -G
    while d.time < 0.8:
        mujoco.mj_step(m, d)
    tilt = lambda: math.degrees(math.acos(min(1.0, d.body("cube").xmat[8])))
    z0, a0, t0, n, clock = float(d.body("cube").xpos[2]), tilt(), d.time, 0, time.perf_counter()
    while d.time < t0 + seconds:
        mujoco.mj_step(m, d)
        n += 1
    clock = (time.perf_counter() - clock) / n * 1e6
    return (z0 - float(d.body("cube").xpos[2])) / seconds * 1e3, (tilt() - a0) / seconds, clock


def creep_speed(timeconst=0.02, impratio=1.0, d=0.95, dw=0.95, mass=0.05, invweight=70.0, contacts=2):
    """Friction rows have no spring, so in steady state force * R = b * speed (elliptic cone)."""
    b = 2 / (dw * timeconst)
    r_normal = (1 - d) / d * invweight                     # d is the impedance at the normal penetration
    return mass * G / contacts * r_normal / impratio / b
# --8<-- [end:grip]


# --8<-- [start:skid]
WHEELS = [(sx, sy) for sx in (1, -1) for sy in (1, -1)]     # front left, front right, rear left, rear right


def skid_steer(shape="sphere", contact='solref="0.02 1"', armature=1e-3, cone="elliptic", impratio=10, mu=0.8, speed=3.0,
               h=0.002, seconds=3.0):
    """4WD robot turning on the spot: expansion factor chi, mean number of wheels on the floor, contacts per wheel."""
    b, l, r, half = 0.30, 0.40, 0.055, 0.02                # wheelbase, track, wheel radius, half width
    size = {"cylinder": f'type="cylinder" size="{r} {half}" zaxis="0 1 0"', "sphere": f'type="sphere" size="{r}"',
            "ellipsoid": f'type="ellipsoid" size="{r} {half} {r}"'}[shape]
    wheels = "".join(f'<body name="w{i}" pos="{sx * b / 2} {sy * l / 2} {r}"><joint name="w{i}" axis="0 1 0" armature="{armature}"/>'
                     f'<geom {size} mass="0.3"/></body>' for i, (sx, sy) in enumerate(WHEELS))
    motors = "".join(f'<velocity joint="w{i}" kv="2" forcerange="-3 3"/>' for i in range(4))
    m, d = model(f'<mujoco><option timestep="{h}" integrator="implicitfast" cone="{cone}" impratio="{impratio}"/>'
                 f'<default><geom friction="{mu} 0.005 0.0001" {contact}/></default><worldbody><geom type="plane" size="5 5 0.1"/>'
                 f'<body name="base"><freejoint/><geom type="box" size="0.18 0.15 0.04" pos="0 0 {r}" mass="6.8" contype="0" conaffinity="0"/>'
                 f"{wheels}</body></worldbody><actuator>{motors}</actuator></mujoco>")
    d.ctrl[:] = [-speed if sy > 0 else speed for _, sy in WHEELS]
    while d.time < 1.0:
        mujoco.mj_step(m, d)
    yaw = spin = touching = ncon = n = 0
    while d.time < 1.0 + seconds:
        mujoco.mj_step(m, d)
        yaw, n, ncon = yaw + d.qvel[5], n + 1, ncon + d.ncon
        touching += len({c.geom2 for c in d.contact})
        spin += np.mean(np.abs(d.qvel[6:10]))
    return 2 * r * spin / (yaw * l), touching / n, ncon / max(touching, 1)


RIGID = 'solref="0.02 1"'                                  # MuJoCo default
TYRE = 'solref="0.04 1" solimp="0.5 0.95 0.002"'           # sinks about a millimetre, like rubber
# --8<-- [end:skid]


# --8<-- [start:mecanum]
R_W, LX, LY, HALF = 0.05, 0.15, 0.18, 0.02                 # wheel radius, half wheelbase, half track, half width
GAMMA = np.array([-1, 1, 1, -1]) * math.pi / 4             # roller angle: FL, FR, RL, RR
MASS, MU = 8.0, 0.8


def mecanum_speeds(vx, vy, w):
    """Wheel speeds (rad/s) that give the body twist, from chapter 02.8."""
    k = LX + LY
    return np.array([vx - vy - k * w, vx + vy + k * w, vx + vy - k * w, vx - vy + k * w]) / R_W


def roller_axis(i):
    """Axis of the roller that touches the floor, in the chassis frame; it carries the traction."""
    return np.array([math.cos(GAMMA[i]), math.sin(GAMMA[i]), 0.0])


def mecanum_xml(kind, rollers=10, h=0.002):
    bodies, pairs, motors = "", "", ""
    for i, (sx, sy) in enumerate(WHEELS):
        at, u = f"{sx * LX} {sy * LY}", roller_axis(i)
        hub = f'<joint name="w{i}" axis="0 1 0" armature="2e-3"/><inertial pos="0 0 0" mass="0.3" diaginertia="3e-4 4e-4 3e-4"/>'
        if kind == "rollers":
            rr, inner, extra = 0.012, "", ""
            for k in range(rollers):
                phi = 2 * math.pi * k / rollers
                centre = (R_W - rr) * np.array([math.sin(phi), 0, -math.cos(phi)])
                forward = np.array([math.cos(phi), 0, math.sin(phi)])       # rim direction at that roller
                axis = math.cos(GAMMA[i]) * forward + math.sin(GAMMA[i]) * np.array([0, 1, 0])
                inner += (f'<body pos="{centre[0]:.5f} 0 {centre[2]:.5f}"><joint axis="{axis[0]:.5f} {axis[1]:.5f} {axis[2]:.5f}" '
                          f'damping="1e-5" armature="1e-6"/><geom type="ellipsoid" size="{rr} {rr} 0.024" '
                          f'zaxis="{axis[0]:.5f} {axis[1]:.5f} {axis[2]:.5f}" mass="0.01" friction="{MU} 0.001 0.0001" contype="0" conaffinity="1"/></body>')
            bodies += f'<body pos="{at} {R_W}">{hub}{inner}</body>'
        elif kind == "pair":                               # the usual shortcut: anisotropic friction on a sphere
            bodies += f'<body pos="{at} {R_W}">{hub}<geom name="g{i}" type="sphere" size="{R_W}" mass="0"/></body>'
        else:                                              # "skate": a capsule on the chassis, along the roller
            rr = 0.02
            bodies += (f'<body pos="{at} {R_W}">{hub}</body><geom name="g{i}" type="capsule" size="{rr} 0.001" mass="0" '
                       f'pos="{at} {rr}" zaxis="{u[0]:.6f} {u[1]:.6f} 0"/>')
        if kind != "rollers":
            pairs += f'<pair geom1="floor" geom2="g{i}" condim="3" friction="{MU} 0.001 0 0 0" solref="0.01 1"/>'
        motors += f'<velocity joint="w{i}" kv="1" forcerange="-3 3"/>'
    return (f'<mujoco><option timestep="{h}" integrator="implicitfast" cone="elliptic" impratio="10"/>'
            f'<worldbody><geom name="floor" type="plane" size="9 9 0.1" friction="{MU}"/><body name="base"><freejoint/>'
            f'<geom type="box" size="0.2 0.14 0.03" pos="0 0 0.07" mass="{MASS}" contype="0" conaffinity="0"/>{bodies}</body></worldbody>'
            f"<contact>{pairs}</contact><actuator>{motors}</actuator></mujoco>")


def drive_skate(m, d):
    """Virtual roller: the capsule surface moves like the wheel rim; the traction goes back to the hub."""
    r_wc = d.body("base").xmat.reshape(3, 3)
    for i in range(4):
        g = m.geom(f"g{i}").id
        w = d.joint(f"w{i}").qvel[0]
        rim = r_wc @ np.array([-w * R_W, 0, 0])            # velocity of the rim at the floor, seen from the chassis
        m.geom_surfacevel[g, :3] = d.geom_xmat[g].reshape(3, 3).T @ rim
    d.qfrc_applied[:] = 0
    force = np.zeros(6)
    for c in range(d.ncon):
        g = d.contact[c].geom[1]
        i = int(m.geom(g).name[1:])
        mujoco.mj_contactForce(m, d, c, force)             # on geom2 (the skate), in the contact frame
        f = d.contact[c].frame.reshape(3, 3).T @ force[:3]
        d.joint(f"w{i}").qfrc_applied[0] -= R_W * float(f @ r_wc[:, 0])


def mecanum_run(kind, twist, yaw0=0.0, seconds=2.0, h=0.002, rollers=10):
    """Mean body twist (m/s, m/s, rad/s) over the last `seconds`, vertical shake (mm), contacts, us per step."""
    m, d = model(mecanum_xml(kind, rollers, h))
    if kind == "skate":
        m.geom_surfacevel[m.geom("g0").id, 0] = 1e-9       # the flag below was computed at compile time
        m.flg_surfacevel = 1
    d.qpos[3:7] = [math.cos(yaw0 / 2), 0, 0, math.sin(yaw0 / 2)]
    d.ctrl[:] = mecanum_speeds(*twist)
    got, z, ncon = np.zeros(3), [], 0
    n, clock = int(round(seconds / h)), time.perf_counter()
    for k in range(n + int(round(0.5 / h))):
        if kind == "skate":
            drive_skate(m, d)
        mujoco.mj_step(m, d)
        if k >= int(round(0.5 / h)):
            v = d.body("base").xmat.reshape(3, 3).T @ d.qvel[:3]
            got += [v[0], v[1], d.qvel[5]]
            z.append(float(d.qpos[2]))
            ncon += d.ncon
    clock = (time.perf_counter() - clock) / (k + 1) * 1e6
    return got / n, 1e3 * float(np.std(z)), ncon / n, clock
# --8<-- [end:mecanum]


# --8<-- [start:belt]
def belt(speed=0.3, mu=0.5, seconds=0.5):
    """A parcel dropped on a conveyor made with geom/surfacevel: time (s) to reach 95 % of belt speed, final speed."""
    m, d = model(f'<mujoco><option cone="elliptic" impratio="10" timestep="0.001"/><default><geom friction="{mu}"/></default><worldbody>'
                 f'<geom type="box" size="1 0.2 0.05" surfacevel="{speed} 0 0 0 0 0"/>'
                 '<body pos="0 0 0.1"><freejoint/><geom type="box" size="0.05 0.05 0.05" mass="0.5"/></body></worldbody></mujoco>')
    reached = None
    while d.time < seconds:
        mujoco.mj_step(m, d)
        if reached is None and d.qvel[0] > 0.95 * speed:
            reached = d.time
    return reached, float(d.qvel[0])
# --8<-- [end:belt]


# ------------------------------------------------------------------------------------ demos
def show_maximal():
    for h in (0.001, 0.005):
        print(f"h = {h}: rod after 10 s: velocity only %.4f m, Baumgarte 0.2 %.4f m, generalized %.15f m"
              % (pendulum_maximal(h, 10), pendulum_maximal(h, 10, 0.2), pendulum_generalized(h, 10)))


def show_integrators():
    for label, gains in (("damping 0.01 in the joint", dict(damping=0.01)), ("kv 0.01 in the servo", dict(kv=0.01)),
                         ("kp 10", dict(kp=10.0)), ("kp 10, kv 0.0632", dict(kp=10.0, kv=0.0632))):
        print(f"{label:26s}", {i: round(1e3 * largest_stable_step(i, **gains), 3) for i in INTEGRATORS}, "ms")
    for h in (0.001, 0.002, 0.005):
        print(f"h = {h}: energy error", {i: f"{100 * energy_drift(i, h):+.3f} %" for i in INTEGRATORS})


def show_contact():
    for solref, solimp in (((0.02, 1.0), {}), ((0.01, 1.0), {}), ((0.004, 1.0), {}), ((0.02, 1.0), dict(d0=0.95)), ((-1e5, -632.0), {})):
        text = "%g %g" % solref
        z = -ball_on_plane(text, f"{solimp.get('d0', 0.9)} 0.95 0.001 0.5 2", seconds=3.0)[-1]
        print(f"solref {text:12s} d0 {solimp.get('d0', 0.9)}: predicted {1e6 * rest_penetration(solref, **solimp):6.1f} um, MuJoCo {1e6 * z:6.1f} um")
    print("impedance at 0, 0.25, 0.5, 1 mm:", [round(impedance(x * 1e-3), 4) for x in (0, 0.25, 0.5, 1)])
    for solref in ("0.02 1", "0.02 0.2", "-10000 0", "-10000 -20", "-10000 -200"):
        print(f"solref {solref:12s}: rebound {100 * bounce_height(solref):.0f} % of the drop")


def show_solver():
    M, a_u, J, a_ref, R, qacc, force = solver_problem()
    a, f, k = newton(M, a_u, J, a_ref, R)
    print(f"{len(R)} rows, {len(a_u)} dofs; Newton: {k} iterations, |a - qacc| = {np.abs(a - qacc).max():.1e}, |f - force| = {np.abs(f - force).max():.1e}")
    _, _, history = pgs(M, a_u, J, a_ref, R, 3000)
    total = lambda x: x.sum()
    for n in (10, 100, 1000, 3000):
        print(f"PGS after {n} sweeps: worst acceleration error %.1e" % np.abs(a_u + np.linalg.solve(M, J.T @ history[n - 1]) - qacc).max(), "sum of forces %.2f N" % total(history[n - 1]))


def show_cone():
    for cone in ("pyramidal", "elliptic"):
        print(cone, {deg: round(slip_force(cone, math.radians(deg)), 3) for deg in (0, 22.5, 45)})
    for kind in ("spin", "roll"):
        print(kind, {c: round(spin_or_roll(c, kind), 2) for c in (1, 3, 4, 6)}, "rad/s left")


def show_grip():
    for label, kw in (("default", {}), ("solref 0.004", dict(solref="0.004 1")), ("pyramidal, impratio 10", dict(impratio=10)),
                      ("elliptic", dict(cone="elliptic")), ("elliptic, impratio 10", dict(cone="elliptic", impratio=10)),
                      ("elliptic, impratio 10, 0.004", dict(cone="elliptic", impratio=10, solref="0.004 1")),
                      ("elliptic, impratio 100, 0.004", dict(cone="elliptic", impratio=100, solref="0.004 1")),
                      ("elliptic, noslip 3", dict(cone="elliptic", noslip=3)), ("default, noslip 3", dict(noslip=3))):
        print(f"{label:32s} creep %8.4f mm/s, tilting %.2f deg/s, %4.1f us/step" % grip(**kw))
    print("formula: elliptic %.4f, impratio 10 %.4f mm/s" % (1e3 * creep_speed(), 1e3 * creep_speed(impratio=10)))
    for condim, noslip in ((3, 0), (4, 0), (4, 3)):
        print(f"off-centre grip, condim {condim}, noslip {noslip}: creep %.3f mm/s, tilting %.2f deg/s"
              % grip(cone="elliptic", impratio=10, condim=condim, noslip=noslip, offset=0.008)[:2])


def show_skid():
    for shape in ("sphere", "ellipsoid", "cylinder"):
        for label, contact in (("default contact", RIGID), ("tyre contact", TYRE)):
            for armature in (1e-3, 1e-2):
                print(f"{shape:9s} {label:15s} armature {armature}: chi %.3f, %.2f wheels on the floor, %.1f contacts per wheel"
                      % skid_steer(shape, contact, armature))
    print("ideal, point contacts: 1 + (B/L)^2 = %.4f" % (1 + (0.30 / 0.40) ** 2))


def show_mecanum():
    for kind in ("rollers", "pair", "skate"):
        for name, twist, yaw in (("forward", (0.3, 0, 0), 0), ("sideways", (0, 0.3, 0), 0), ("sideways, heading 45 deg", (0, 0.3, 0), math.pi / 4),
                                 ("spin", (0, 0, 1.0), 0)):
            got, shake, ncon, clock = mecanum_run(kind, twist, yaw)
            print(f"{kind:8s} {name:25s} got {np.round(got, 3)}  shake {shake:.3f} mm  {ncon:.1f} contacts  {clock:.0f} us/step")


def show_belt():
    t, v = belt()
    print(f"belt 0.3 m/s, mu 0.5: 95 % after {1e3 * t:.0f} ms (theory {1e3 * 0.95 * 0.3 / (0.5 * G):.0f} ms), final {v:.3f} m/s")


PARTS = {"maximal": show_maximal, "integrators": show_integrators, "contact": show_contact, "solver": show_solver,
         "cone": show_cone, "grip": show_grip, "skid": show_skid, "mecanum": show_mecanum, "belt": show_belt}

if __name__ == "__main__":
    for part in sys.argv[1:] or PARTS:
        print(f"== {part}")
        PARTS[part]()
