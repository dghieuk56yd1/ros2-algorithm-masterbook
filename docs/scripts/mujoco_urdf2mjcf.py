"""URDF -> MJCF: audit the inertias, convert, add what URDF cannot say, check the result.
Also small models for the MJCF chapter: closed loop, convex hull, actuators, sensors.

Needs numpy and mujoco (tested with 3.17.0 and 4.2.0); no ROS. Units: m, rad, kg, N, N.m, s.
Usage: python3 mujoco_urdf2mjcf.py [part ...]
       python3 mujoco_urdf2mjcf.py --urdf robot.urdf [--free] [--meshdir DIR] --out robot.xml
"""
import math
import sys
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from se3_quaternion_slerp import exp_so3, make_t

# --8<-- [start:shape]
def shape_inertia(geometry, m):
    """Principal inertia (kg.m^2) of a solid box, cylinder (axis z) or sphere of mass m."""
    g = geometry[0]
    if g.tag == "box":
        x, y, z = map(float, g.get("size").split())
        return m / 12 * np.array([y * y + z * z, x * x + z * z, x * x + y * y])
    r = float(g.get("radius"))
    if g.tag == "sphere":
        return np.full(3, 0.4 * m * r * r)
    h = float(g.get("length"))
    return np.array([m * (3 * r * r + h * h) / 12] * 2 + [m * r * r / 2])


def inertia_box(m, principal):
    """Sides (m) of the uniform box that has this mass and these principal inertias."""
    a, b, c = principal
    return np.sqrt(np.maximum(6 / m * np.array([b + c - a, a + c - b, a + b - c]), 0))
# --8<-- [end:shape]


# --8<-- [start:audit]
def audit(urdf):
    """Yield (link, mass, problem) for every link whose inertial block will hurt."""
    root = ET.fromstring(urdf)
    child_of = {j.find("child").get("link"): j for j in root.findall("joint")}
    for link in root.findall("link"):
        name, joint = link.get("name"), child_of.get(link.get("name"))
        moving = joint is not None and joint.get("type") != "fixed"
        block = link.find("inertial")
        m = float(block.find("mass").get("value")) if block is not None else 0.0
        if m <= 0:
            if moving:
                yield name, m, "moving link without mass"
            continue
        i = {k: float(v) for k, v in block.find("inertia").attrib.items()}
        full = np.array([[i["ixx"], i["ixy"], i["ixz"]], [i["ixy"], i["iyy"], i["iyz"]],
                         [i["ixz"], i["iyz"], i["izz"]]])
        p = np.linalg.eigvalsh(full)                      # ascending
        if p[0] <= 0:
            yield name, m, "inertia is not positive definite"
        elif p[0] + p[1] < p[2] * (1 - 1e-9):
            yield name, m, "breaks the triangle inequality"
        solid = link.find("collision/geometry")
        if solid is not None and solid[0].tag != "mesh" and p[0] > 0:
            ratio = p[2] / max(shape_inertia(solid, m))
            if not 0.2 < ratio < 5:
                yield name, m, f"{ratio:.1f} x the inertia of its own shape"
# --8<-- [end:audit]


# --8<-- [start:tag]
def tag_urdf(urdf, **compiler):
    """Insert the <mujoco><compiler .../></mujoco> extension as the first child of <robot>."""
    root = ET.fromstring(urdf)
    old = root.find("mujoco")
    if old is not None:
        root.remove(old)
    options = {"fusestatic": "false",       # keep tool0, camera_link, ... long enough to read them
               "discardvisual": "false",    # keep <visual> as geoms of group 1
               "balanceinertia": "false",   # let a broken inertia stop the compiler
               **compiler}
    ext = ET.Element("mujoco")
    ET.SubElement(ext, "compiler", options)
    root.insert(0, ext)
    return ET.tostring(root, encoding="unicode")
# --8<-- [end:tag]


def quat_matrix(q):
    out = np.zeros(9)
    mujoco.mju_quat2Mat(out, np.asarray(q, float))
    return out.reshape(3, 3)


def quat_product(a, b):
    out = np.zeros(4)
    mujoco.mju_mulQuat(out, np.asarray(a, float), np.asarray(b, float))
    return out


# --8<-- [start:convert]
def repair_inertia(urdf, links=None):
    """Replace the inertia tensor of the audited links by that of their collision shape."""
    root = ET.fromstring(urdf)
    bad = {n for n, m, _ in audit(urdf) if m > 0} if links is None else set(links)
    for link in root.findall("link"):
        solid = link.find("collision/geometry")
        if link.get("name") in bad and solid is not None:
            block = link.find("inertial")
            p = shape_inertia(solid, float(block.find("mass").get("value")))
            for old in block.findall("origin"):
                block.remove(old)
            block.insert(0, link.find("collision/origin"))         # same frame as the shape
            block.find("inertia").attrib.update(
                {k: "0" for k in ("ixy", "ixz", "iyz")} | {k: repr(float(v)) for k, v in zip(("ixx", "iyy", "izz"), p)})
    return ET.tostring(root, encoding="unicode")


def convert(urdf, free=False, joints=None, exclude=(), **compiler):
    """URDF text -> MjSpec. joints: {name: dict(armature, damping, frictionloss, kp, kv, vel)}."""
    spec = mujoco.MjSpec.from_string(tag_urdf(urdf, **compiler))
    root = spec.worldbody.first_body()
    if free:
        root.add_freejoint(name="root")
    # 1. a massless link that only marks a frame becomes a site of its parent, with its own sites
    for body in reversed(spec.bodies[1:]):
        if not body.joints and not body.geoms and body.mass == 0 and body.first_body() is None:
            r, up = quat_matrix(body.quat), body.parent
            sites = [(body.name, body.pos.copy(), body.quat.copy())]
            sites += [(s.name, body.pos + r @ s.pos, quat_product(body.quat, s.quat)) for s in body.sites]
            spec.delete(body)
            for name, pos, quat in sites:
                up.add_site(name=name, pos=pos, quat=quat)
    # 2. what URDF has no words for
    for name, p in (joints or {}).items():
        j = spec.joint(name)
        j.armature = p.get("armature", 0.0)
        j.frictionloss = p.get("frictionloss", 0.0)
        j.damping = [p.get("damping", 0.0), 0, 0]
        if "kp" in p or "vel" in p:
            a = spec.add_actuator(name=name, target=name, trntype=mujoco.mjtTrn.mjTRN_JOINT)
            if "kp" in p:
                a.set_to_position(kp=p["kp"], kv=p.get("kv", 0.0))
                a.ctrlrange = j.range
            else:
                a.set_to_velocity(kv=p["vel"])
                a.ctrlrange = [-p["wmax"], p["wmax"]]
            if "force" in p:
                a.forcerange = [-p["force"], p["force"]]
    for a, b in exclude:
        spec.add_exclude(bodyname1=a, bodyname2=b)
    return spec
# --8<-- [end:convert]


# --8<-- [start:check]
def urdf_fk(urdf, q):
    """Pose of every link by walking the URDF tree with plain matrices; q: {joint: rad}."""
    root = ET.fromstring(urdf)
    def origin(e):
        o = e.find("origin")
        xyz, rpy = [np.array((o.get(k) if o is not None and o.get(k) else "0 0 0").split(), float)
                    for k in ("xyz", "rpy")]
        r = exp_so3([0, 0, rpy[2]]) @ exp_so3([0, rpy[1], 0]) @ exp_so3([rpy[0], 0, 0])
        return make_t(r, xyz)
    joints = root.findall("joint")
    children = {j.find("child").get("link") for j in joints}
    poses = {l.get("name"): np.eye(4) for l in root.findall("link") if l.get("name") not in children}
    while len(poses) <= len(joints):
        for j in joints:
            parent, child = j.find("parent").get("link"), j.find("child").get("link")
            if parent in poses and child not in poses:
                t = poses[parent] @ origin(j)
                if j.get("type") != "fixed":
                    axis = np.array(j.find("axis").get("xyz").split(), float)
                    t = t @ make_t(exp_so3(axis * q.get(j.get("name"), 0.0)), np.zeros(3))
                poses[child] = t
    return poses


def lost_links(urdf, model):
    """Links of the URDF that are neither a body nor a site of the model."""
    names = [l.get("name") for l in ET.fromstring(urdf).findall("link")]
    return [n for n in names if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, n) < 0
            and mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, n) < 0]


def worst_fk_error(urdf, model, trials=100, seed=0):
    """Largest position error (m) and rotation error (Frobenius) over random joint angles."""
    rng, data = np.random.default_rng(seed), mujoco.MjData(model)
    hinges = [j for j in range(model.njnt) if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE]
    dp = dr = 0.0
    for _ in range(trials):
        q = {model.joint(j).name: rng.uniform(-1.5, 1.5) for j in hinges}
        for j in hinges:
            data.qpos[model.jnt_qposadr[j]] = q[model.joint(j).name]
        mujoco.mj_kinematics(model, data)
        for name, t in urdf_fk(urdf, q).items():
            for kind, pos, mat in ((mujoco.mjtObj.mjOBJ_BODY, data.xpos, data.xmat),
                                   (mujoco.mjtObj.mjOBJ_SITE, data.site_xpos, data.site_xmat)):
                k = mujoco.mj_name2id(model, kind, name)
                if k > 0 or (k == 0 and kind == mujoco.mjtObj.mjOBJ_SITE):
                    dp = max(dp, np.abs(pos[k] - t[:3, 3]).max())
                    dr = max(dr, np.linalg.norm(mat[k].reshape(3, 3) - t[:3, :3]))
    return dp, dr
# --8<-- [end:check]


# ---------------------------------------------------------------- the two robots, as plain URDF
def _link(name, geometry, z, mass, inertia, com=None):
    g = f'<origin xyz="0 0 {z}"/><geometry>{geometry}</geometry>'
    ixx, iyy, izz = inertia
    return (f'<link name="{name}"><visual>{g}</visual><collision>{g}</collision>'
            f'<inertial><origin xyz="0 0 {z if com is None else com}"/><mass value="{mass}"/>'
            f'<inertia ixx="{ixx}" iyy="{iyy}" izz="{izz}" ixy="0" ixz="0" iyz="0"/></inertial></link>')


def _joint(name, kind, parent, child, xyz, axis=None, limit="", rpy="0 0 0"):
    a = f'<axis xyz="{axis}"/>' if axis else ""
    return (f'<joint name="{name}" type="{kind}"><parent link="{parent}"/><child link="{child}"/>'
            f'<origin xyz="{xyz}" rpy="{rpy}"/>{a}{limit}</joint>')


def arm_urdf():
    """The arm of repo C, reduced to its collision shapes, masses, limits and frames."""
    from manipulator_dls_ik import JOINTS
    size = {"base_link": (0.060, 0.060, 0.3), "link1": (0.0325, 0.030, 0.095), "link2": (0.120, 0.020, 0.095),
            "link3": (0.040, 0.020, 0.0334), "link4": (0.090, 0.020, 0.0434), "link5": (0.040, 0.016, 0.0534)}
    x = '<robot name="arm"><link name="world"/>'
    for name, (length, r, m) in size.items():
        x += _link(name, f'<cylinder length="{length}" radius="{r}"/>', length / 2, m, [1e-4] * 3)
    x += _link("finger_link", '<box size="0.01 0.02 0.04"/>', 0.02, 0.02, [1e-5] * 3, com=0)
    x += "".join(f'<link name="{n}"/>' for n in ("tool0", "camera_link", "camera_optical_frame", "ultrasonic_link"))
    x += _joint("world_joint", "fixed", "world", "base_link", "0 0 0")
    names = list(size)
    for k, (o, axis, lo, hi) in enumerate(JOINTS):
        x += _joint(f"joint{k + 1}", "revolute", names[k], names[k + 1], "%g %g %g" % tuple(o), "%g %g %g" % tuple(axis),
                    f'<limit lower="{lo}" upper="{hi}" velocity="1.5" effort="{0.9 if k < 3 else 0.18}"/>')
    x += _joint("gripper_joint", "revolute", "link5", "finger_link", "0 0.015 0.04", "1 0 0",
                '<limit lower="0" upper="1.23" velocity="3" effort="0.18"/>')
    x += _joint("tool0_joint", "fixed", "link5", "tool0", "0 0 0.1")
    x += _joint("camera_joint", "fixed", "link5", "camera_link", "-0.045 0 0.031", rpy=f"0 {-math.pi / 2} 0")
    x += _joint("camera_optical_joint", "fixed", "camera_link", "camera_optical_frame", "0 0 0",
                rpy=f"{-math.pi / 2} 0 {-math.pi / 2}")
    x += _joint("ultrasonic_joint", "fixed", "link5", "ultrasonic_link", "-0.065 0 0.033", rpy=f"0 {-math.pi / 2} 0")
    return x + "</robot>"


# rotor inertia seen at the output shaft, viscous and dry friction, servo stiffness: assumed
# values for hobby servos, to be measured as in chapter 04
SERVO = dict(armature=2e-3, damping=0.03, frictionloss=0.03, kp=10.0, kv=0.3)
ARM_JOINTS = {**{f"joint{k}": dict(SERVO, force=0.9) for k in (1, 2, 3)},
              **{n: dict(SERVO, armature=3e-4, damping=5e-3, frictionloss=0.01, kp=3.0, kv=0.06, force=0.18)
                 for n in ("joint4", "joint5", "gripper_joint")}}


# --8<-- [start:coast]
def coast(speed=10.0, times=(0.05, 0.1, 0.2), **joint):
    """Speed (rad/s) of a free disc (I = 1e-3 kg.m^2) at some times after a flick."""
    attributes = " ".join(f'{k}="{v}"' for k, v in joint.items())
    m = mujoco.MjModel.from_xml_string(
        f'<mujoco><option integrator="implicitfast" timestep="0.0005"/><worldbody><body><joint name="j" axis="0 0 1" {attributes}/>'
        '<inertial pos="0 0 0" mass="0.1" diaginertia="1e-3 1e-3 1e-3"/></body></worldbody></mujoco>')
    d, out = mujoco.MjData(m), []
    d.qvel[0] = speed
    for t in times:
        while d.time < t - 1e-9:
            mujoco.mj_step(m, d)
        out.append(float(d.qvel[0]))
    return out
# --8<-- [end:coast]


# --8<-- [start:mimic]
def squeeze(coupling, push=2.0, seconds=1.0):
    """Two-finger gripper, one motor. Push one finger with `push` N; return both finger positions (mm)."""
    joint = ('<equality><joint joint1="left" joint2="right" polycoef="0 1 0 0 0" solref="0.004 1"/></equality>'
             if coupling == "equality" else "")
    m = mujoco.MjModel.from_xml_string(f"""<mujoco><option integrator="implicitfast"/>
      <default><joint type="slide" range="0 0.04" damping="5" armature="0.05"/>
        <geom type="box" size="0.005 0.01 0.02" mass="0.02" contype="0" conaffinity="0"/></default>
      <worldbody><body name="left" pos="0.045 0 0"><joint name="left" axis="-1 0 0"/><geom/></body>
                 <body name="right" pos="-0.045 0 0"><joint name="right" axis="1 0 0"/><geom/></body></worldbody>
      <tendon><fixed name="grip"><joint joint="left" coef="0.5"/><joint joint="right" coef="0.5"/></fixed></tendon>
      {joint}<actuator><position tendon="grip" kp="400" dampratio="1" ctrlrange="0 0.04"/></actuator></mujoco>""")
    d = mujoco.MjData(m)
    d.ctrl[0] = 0.02
    d.xfrc_applied[m.body("left").id, 0] = push              # against the closing direction of "left"
    while d.time < seconds:
        mujoco.mj_step(m, d)
    return [1e3 * float(d.joint(n).qpos[0]) for n in ("left", "right")]
# --8<-- [end:mimic]


# --8<-- [start:spaces]
def spaces():
    """A free body spinning about its own x axis: qpos has 7 numbers, qvel has 6."""
    m = mujoco.MjModel.from_xml_string(
        '<mujoco><option gravity="0 0 0"/><worldbody><body><freejoint/><geom size="0.1"/></body></worldbody></mujoco>')
    naive, right = np.array([0, 0, 0, 1, 0, 0, 0.0]), np.array([0, 0, 0, 1, 0, 0, 0.0])
    v, h = np.array([0, 0, 0, 2.0, 0, 0]), 0.5
    mujoco.mj_integratePos(m, right, v, h)                   # quaternion exponential, |q| = 1
    naive[4:7] += h * v[3:]                                  # what adding vectors would do
    return m.nq, m.nv, right, naive
# --8<-- [end:spaces]


# --8<-- [start:loop]
def tray_xml(solref="0.02 1", equality=True):
    """Tipping tray of repo B: hinge + cylinder + rod, closed by one <connect> (own small copy)."""
    loop = (f'<equality><connect name="pin" body1="rod" body2="tray" anchor="0 0 0.1277" solref="{solref}"/>'
            "</equality>") if equality else ""
    return f"""<mujoco><compiler angle="degree"/><option integrator="implicitfast"/>
  <worldbody>
    <body name="tray" pos="0 -0.24 0.27">
      <joint name="tilt" axis="1 0 0" range="0 40" damping="2"/>
      <geom type="box" pos="0 0.24 0.03" size="0.26 0.26 0.0075" mass="4.5" contype="0" conaffinity="0"/>
      <site name="pin_tray" pos="0 0.16 0.0075"/>
    </body>
    <body name="barrel" pos="0 -0.04 0.05" euler="9.972 0 0">
      <joint name="base" axis="1 0 0"/>
      <geom type="cylinder" fromto="0 0 0 0 0 0.2" size="0.0185" mass="0.5" contype="0" conaffinity="0"/>
      <body name="rod" pos="0 0 0.1032">
        <joint name="stroke" type="slide" axis="0 0 1" range="0 0.1127" armature="0.05" damping="400"/>
        <geom type="cylinder" fromto="0 0 0 0 0 0.1277" size="0.006" mass="0.15" contype="0" conaffinity="0"/>
        <site name="pin_rod" pos="0 0 0.1277"/>
      </body>
    </body>
  </worldbody>
  {loop}
  <actuator><motor name="push" joint="stroke" ctrlrange="0 600"/></actuator>
</mujoco>"""


def lift_tray(solref, push, load=0.0, seconds=3.0):
    """Tilt (deg), pin force (N), final and largest gap between the pins (mm) for a push of `push` N."""
    m = mujoco.MjModel.from_xml_string(tray_xml(solref))
    d = mujoco.MjData(m)
    d.ctrl[0] = push
    tray, gap = m.body("tray").id, [0.0]
    while d.time < seconds:
        d.xfrc_applied[tray, 2] = -load
        mujoco.mj_step(m, d)
        gap.append(1e3 * np.linalg.norm(d.site("pin_rod").xpos - d.site("pin_tray").xpos))
    return math.degrees(d.joint("tilt").qpos[0]), np.linalg.norm(d.efc_force[:3]), gap[-1], max(gap)
# --8<-- [end:loop]


# --8<-- [start:hull]
def bin_mesh(size=(0.20, 0.20, 0.10), wall=0.01):
    """Open box as one watertight triangle mesh: 16 vertices, 28 faces."""
    x, y, z = size[0] / 2, size[1] / 2, size[2]
    sq = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]], float)
    ring = lambda a, b, h: np.c_[sq * [a, b], np.full(4, h)]
    v = np.vstack([ring(x, y, 0), ring(x, y, z), ring(x - wall, y - wall, z), ring(x - wall, y - wall, wall)])
    f = [[0, 2, 1], [0, 3, 2], [12, 13, 14], [12, 14, 15]]             # bottom, inner floor
    for low in (0, 4, 8):                                              # outer wall, rim, inner wall
        for i in range(4):
            j = (i + 1) % 4
            f += [[low + i, low + j, low + 4 + j], [low + i, low + 4 + j, low + 4 + i]]
    return v, np.array(f)


def mesh_volume(v, f):
    """Volume enclosed by a closed mesh, sum of signed tetrahedra (divergence theorem)."""
    a, b, c = v[f[:, 0]], v[f[:, 1]], v[f[:, 2]]
    return float(np.einsum("ij,ij->", a, np.cross(b, c)) / 6)


def drop_into_bin(parts, inertia="exact", seconds=1.0):
    """Height (m) at which a ball of radius 2 cm comes to rest, and the mass of the bin."""
    text = lambda a: " ".join(f"{x:.6g}" for x in np.ravel(a))
    asset = "".join(f'<mesh name="p{i}" vertex="{text(v)}" face="{text(f)}" inertia="{inertia}"/>'
                    for i, (v, f) in enumerate(parts))
    geoms = "".join(f'<geom type="mesh" mesh="p{i}" density="1000"/>' for i in range(len(parts)))
    m = mujoco.MjModel.from_xml_string(
        f'<mujoco><asset>{asset}</asset><worldbody><body name="bin">{geoms}</body>'
        '<body name="ball" pos="0.03 0.02 0.2"><freejoint/><geom size="0.02" condim="6" friction="1 0.005 0.002"/></body>'
        "</worldbody></mujoco>")
    d = mujoco.MjData(m)
    while d.time < seconds:
        mujoco.mj_step(m, d)
    return float(d.body("ball").xpos[2]), float(m.body("bin").mass[0])


def bin_as_boxes(size=(0.20, 0.20, 0.10), wall=0.01):
    """The same bin split by hand into five convex boxes (each one a mesh)."""
    x, y, z = size
    boxes = [((0, 0, wall / 2), (x, y, wall))]
    for s in (-1, 1):
        boxes.append(((s * (x - wall) / 2, 0, (z + wall) / 2), (wall, y, z - wall)))
        boxes.append(((0, s * (y - wall) / 2, (z + wall) / 2), (x - 2 * wall, wall, z - wall)))
    f = np.array([[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4], [1, 2, 6], [1, 6, 5],
                  [2, 3, 7], [2, 7, 6], [3, 0, 4], [3, 4, 7]])
    unit = np.array([[-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1], [-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1]])
    return [(np.array(c) + unit * np.array(s) / 2, f) for c, s in boxes]
# --8<-- [end:hull]


def bin_by_coacd(threshold=0.05, **kw):
    """Automatic decomposition; needs `pip install coacd`."""
    import coacd
    coacd.set_log_level("error")
    v, f = bin_mesh()
    return [(np.asarray(a), np.asarray(b)) for a, b in coacd.run_coacd(coacd.Mesh(v, f), threshold=threshold, **kw)]


# --8<-- [start:actuator]
def arm1(actuator, joint=""):
    """One hinge with a 0.2 kg point load 0.15 m away; the link itself weighs nothing much."""
    return mujoco.MjModel.from_xml_string(
        f'<mujoco><option integrator="implicitfast"/><worldbody><body><joint name="j" axis="0 1 0" {joint}/>'
        '<geom size="0.01" pos="0.15 0 0" mass="0.2" contype="0" conaffinity="0"/></body></worldbody>'
        f"<actuator>{actuator}</actuator></mujoco>")


def actuator_force(actuator, q, v, u):
    """actuator_force (N.m) at angle q, speed v, control u."""
    m = arm1(actuator)
    d = mujoco.MjData(m)
    d.qpos[0], d.qvel[0], d.ctrl[0] = q, v, u
    mujoco.mj_forward(m, d)
    return float(d.actuator_force[0])


def hold_error(kp, seconds=4.0):
    """Angle error (rad) of a position actuator that holds the load level."""
    m = arm1(f'<position joint="j" kp="{kp}" dampratio="1"/>')
    d = mujoco.MjData(m)
    while d.time < seconds:
        mujoco.mj_step(m, d)
    return float(d.qpos[0])
# --8<-- [end:actuator]


# --8<-- [start:sensors]
SENSOR_XML = """<mujoco><option integrator="implicitfast"/>
  <worldbody><geom name="wall" type="box" pos="1.05 0 0.5" size="0.05 1 0.5"/>
    <body name="cart" pos="0 0 0.3"><joint name="x" type="slide" axis="1 0 0"/>
      <geom name="cart" type="box" size="0.1 0.1 0.05" mass="2"/>
      <site name="imu"/><site name="eye" pos="0.1 0 0" zaxis="1 0 0"/>
      <body name="mast" pos="0 0 0.05"><geom name="mast" type="capsule" fromto="0 0 0 0 0 0.2" size="0.01" mass="0.5"/>
        <site name="flange"/></body>
    </body></worldbody>
  <actuator><motor name="push" joint="x"/></actuator>
  <sensor><accelerometer name="accel" site="imu"/><gyro name="gyro" site="imu"/>
    <framepos name="pos" objtype="site" objname="eye"/><rangefinder name="range" site="eye"/>
    <force name="force" site="flange"/><torque name="torque" site="flange"/>
    <jointpos name="q" joint="x"/><jointvel name="dq" joint="x"/></sensor></mujoco>"""


def read_sensors(push):
    m = mujoco.MjModel.from_xml_string(SENSOR_XML)
    d = mujoco.MjData(m)
    d.ctrl[0] = push
    mujoco.mj_forward(m, d)
    return {m.sensor(i).name: d.sensor(i).data.copy() for i in range(m.nsensor)}
# --8<-- [end:sensors]


# ------------------------------------------------------------------------------------ demos
def show_raw():
    urdf = arm_urdf()
    m = mujoco.MjModel.from_xml_string(urdf)
    print("raw arm:", [m.body(i).name for i in range(m.nbody)], "nu", m.nu, "mass %.3f kg" % m.body_mass.sum())


def show_audit():
    for link, m, text in audit(arm_urdf()):
        print(f"{link:12s} {m:.4f} kg  {text}")
    for m, i in ((0.0334, 1e-4), (0.095, 1e-4)):
        print(f"box of {m} kg, I = {i}: side {1e3 * inertia_box(m, [i] * 3)[0]:.0f} mm")


def show_convert():
    urdf = arm_urdf()
    for name, u in (("as given", urdf), ("repaired", repair_inertia(urdf))):
        for tag, joints in (("no armature", None), ("armature", ARM_JOINTS)):
            m = convert(u, joints=joints).compile()
            d = mujoco.MjData(m)
            mujoco.mj_forward(m, d)
            full = np.zeros((m.nv, m.nv))
            mujoco.mj_fullM(m, d, full)
            print(f"{name}, {tag}: M(joint4) = {full[3, 3]:.2e}, M(joint5) = {full[4, 4]:.2e}, cond(M) = {np.linalg.cond(full):.0f}")
    m = convert(urdf, joints=ARM_JOINTS).compile()
    print("sites:", [m.site(i).name for i in range(m.nsite)], "lost:", lost_links(urdf, m), " FK error %.1e m, %.1e" % worst_fk_error(urdf, m))


def show_spaces():
    nq, nv, right, naive = spaces()
    print(f"nq {nq}, nv {nv}; mj_integratePos {np.round(right[3:], 4)}, |q| = {np.linalg.norm(right[3:]):.4f}; "
          f"adding vectors {naive[3:]}, |q| = {np.linalg.norm(naive[3:]):.4f}")


def show_coast():
    for joint in ({}, {"damping": 0.01}, {"frictionloss": 0.05}, {"armature": 1e-3, "damping": 0.01}):
        print(f"{joint}: {np.round(coast(**joint), 2)} rad/s")


def show_mimic():
    for coupling in ("tendon", "equality"):
        print(coupling, "left %.2f mm, right %.2f mm" % tuple(squeeze(coupling)))


def show_loop():
    for solref in ("0.02 1", "0.004 1"):
        for push in (300.0, 500.0):
            print("solref %-8s push %3.0f N: tilt %5.2f deg, pin force %4.0f N, gap %.2f mm, worst %.2f mm" % (solref, push, *lift_tray(solref, push)))


def show_hull():
    v, f = bin_mesh()
    print("mesh volume %.1f cm3, hull %.1f cm3" % (1e6 * mesh_volume(v, f), 1e6 * 0.2 * 0.2 * 0.1))
    for inertia in ("legacy", "convex", "exact"):
        print(f"one mesh, inertia={inertia}: ball rests at %.3f m, bin %.2f kg" % drop_into_bin([(v, f)], inertia))
    print("five boxes: ball rests at %.3f m, bin %.2f kg" % drop_into_bin(bin_as_boxes()))
    try:
        parts = bin_by_coacd()
        print(f"CoACD: {len(parts)} parts, ball rests at %.3f m, bin %.2f kg" % drop_into_bin(parts))
    except ImportError:
        print("CoACD not installed, skipped")


def show_actuators():
    q, v, u = 0.3, 0.5, 0.4
    for name, xml in (("motor", '<motor joint="j" gear="20"/>'),
                      ("position", '<position joint="j" kp="10" kv="0.3"/>'),
                      ("velocity", '<velocity joint="j" kv="0.3"/>'),
                      ("general", '<general joint="j" gainprm="10" biastype="affine" biasprm="0 -10 -0.3"/>')):
        print(f"{name:9s} {actuator_force(xml, q, v, u):+.4f} N.m")
    for kp in (2, 10, 50):
        print(f"kp {kp}: sags {math.degrees(hold_error(kp)):.2f} deg")


def show_sensors():
    for push in (0.0, 5.0):
        print(f"push {push} N:", {k: np.round(x, 3).tolist() for k, x in read_sensors(push).items()})


PARTS = {"raw": show_raw, "audit": show_audit, "convert": show_convert, "spaces": show_spaces,
         "coast": show_coast, "mimic": show_mimic, "loop": show_loop, "hull": show_hull,
         "actuators": show_actuators, "sensors": show_sensors}


def main(argv):
    if "--urdf" in argv:
        path, out = argv[argv.index("--urdf") + 1], argv[argv.index("--out") + 1] if "--out" in argv else None
        urdf = open(path, encoding="utf-8").read()
        for link, m, text in audit(urdf):
            print(f"{link}: {text}", file=sys.stderr)
        mesh = dict(meshdir=argv[argv.index("--meshdir") + 1], strippath="true") if "--meshdir" in argv else {}
        spec = convert(urdf, free="--free" in argv, **mesh)
        model = spec.compile()
        print("lost links:", lost_links(urdf, model), file=sys.stderr)
        if "--free" not in argv:
            print("FK error %.1e m, %.1e" % worst_fk_error(urdf, model), file=sys.stderr)
        xml = spec.to_xml()
        open(out, "w", encoding="utf-8").write(xml) if out else print(xml)
        return
    for name in argv or PARTS:
        print(f"== {name}")
        PARTS[name]()


if __name__ == "__main__":
    main(sys.argv[1:])
