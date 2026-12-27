"""Ready to run MJCF scenes of repo A (3 wheel AMR) and repo C (5 axis arm) built from their own URDF.

URDF -> mujoco_urdf2mjcf.convert -> actuators, contact settings, sensors, floor that URDF cannot express.
Numbers marked (guess) are starting points: measure them with mujoco_sysid.py.
Usage: xacro .../amr_3wd.urdf.xacro > amr.urdf; python3 mujoco_robots.py amr amr.urdf amr.xml
       xacro .../arm.urdf.xacro use_mock_hardware:=true > arm.urdf; python3 mujoco_robots.py arm arm.urdf arm.xml
"""
import math
import sys

import mujoco
from mujoco_urdf2mjcf import convert, repair_inertia

G, S = mujoco.mjtGeom, mujoco.mjtSensor


# --8<-- [start:common]
def scene(spec):
    """Solver settings of section 25.7.2, geom groups for lidar and camera, light and floor."""
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.cone, spec.option.impratio = mujoco.mjtCone.mjCONE_ELLIPTIC, 10
    spec.option.timestep = 0.002
    for g in spec.geoms:                                            # so far there is only the robot
        g.group = 3 if g.contype or g.conaffinity else 2            # 0 is the world, seen by the lidar
    spec.worldbody.add_light(pos=[0, 0, 3], dir=[0, 0, -1])
    spec.worldbody.add_geom(name="floor", type=G.mjGEOM_PLANE, size=[4, 4, 0.1], rgba=[0.7, 0.7, 0.7, 1])
    return spec


def motor(kind, kt=0.6, w0=15.0):
    """(guess) stall torque 0.6 N.m, no-load speed 15 rad/s, rotor inertia seen by the wheel 0.002 kg.m^2."""
    wheel = dict(armature=0.002, damping=0.01, frictionloss=0.03, vel=2.0, wmax=w0, force=kt)
    servo = dict(armature=0.002, damping=0.05, frictionloss=0.02, kp=20.0, kv=0.5)
    return wheel if kind == "wheel" else servo
# --8<-- [end:common]


# --8<-- [start:amr]
def amr(urdf):
    """Repo A: `laser_frame` comes from the URDF; the IMU site is new, the real robot has none."""
    spec = scene(convert(urdf, free=True, discardvisual="false",
                         joints={f"{side}_wheel_joint": motor("wheel") for side in ("left", "right")}))
    for g in spec.geoms:
        if g.group != 3:
            continue
        if g.type == G.mjGEOM_SPHERE:                               # the caster only carries weight
            g.condim, g.priority = 1, 1
        elif g.parent.name.endswith("wheel_link") and g.type == G.mjGEOM_CYLINDER:
            r, half = g.size[0], g.size[1]                          # round tyre: one contact point, no edges
            g.type, g.size = G.mjGEOM_ELLIPSOID, [r, r, 2 * half]
            g.condim, g.priority, g.friction, g.solref = 4, 1, [0.9, 0.005, 1e-4], [0.01, 1]
    spec.body("laser_frame").add_site(name="laser_frame")           # where the rays start
    spec.body("base_footprint").add_site(name="imu_link", pos=[0, 0, 0.08])
    for name, kind in (("gyro", S.mjSENS_GYRO), ("accel", S.mjSENS_ACCELEROMETER), ("quat", S.mjSENS_FRAMEQUAT)):
        spec.add_sensor(name="imu_" + name, type=kind, objtype=mujoco.mjtObj.mjOBJ_SITE, objname="imu_link")
    for k, (x, y) in enumerate(((2.05, 0), (-2.05, 0), (0, 2.05), (0, -2.05))):
        spec.worldbody.add_geom(name=f"wall{k}", type=G.mjGEOM_BOX, pos=[x, y, 0.25],
                                size=[0.05 if x else 2, 0.05 if y else 2, 0.25])
    spec.worldbody.add_geom(name="column", type=G.mjGEOM_CYLINDER, pos=[1.2, 0.6, 0.25], size=[0.1, 0.25, 0])
    return spec
# --8<-- [end:amr]


# --8<-- [start:arm]
def arm(urdf):
    """Repo C: position servos, repaired inertias, wrist camera at `camera_optical_frame`, one cube."""
    joints = {f"joint{k}": motor("servo") for k in range(1, 6)} | {"gripper_joint": motor("servo")}
    spec = scene(convert(repair_inertia(urdf), joints=joints, discardvisual="false"))
    optical = next(s for s in spec.sites if s.name == "camera_optical_frame")
    q = optical.quat                                                # optical: z forward, y down
    flip = [-q[1], q[0], q[3], -q[2]]                               # MuJoCo camera: z backward, y up (q * i)
    optical.parent.add_camera(name="wrist", pos=optical.pos, quat=flip,
                              fovy=2 * math.degrees(math.atan(240 / 600)))       # f = 600 px at 480 rows
    cube = spec.worldbody.add_body(name="cube", pos=[0.15, 0, 0.0125])
    cube.add_freejoint()
    cube.add_geom(type=G.mjGEOM_BOX, size=[0.0125] * 3, mass=0.02, rgba=[0.9, 0.2, 0.1, 1], condim=4)
    return spec
# --8<-- [end:arm]


if __name__ == "__main__":
    build = {"amr": amr, "arm": arm}[sys.argv[1]]
    built = build(open(sys.argv[2], encoding="utf-8").read())
    built.compile()
    open(sys.argv[3], "w", encoding="utf-8").write(built.to_xml())
