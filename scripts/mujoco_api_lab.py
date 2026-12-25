"""MuJoCo Python API: what is fresh after mj_step, Jacobians, rays, images, speed, threads.

Needs numpy and mujoco (tested with 3.17.0 and 4.2.0); no ROS. Rendering needs EGL or OSMesa:
Usage: MUJOCO_GL=egl python3 mujoco_api_lab.py [stale jac ray pixels speed threads]
"""
import math
import sys
import threading
import time

import mujoco
import numpy as np

ARM = """
<mujoco>
  <option timestep="0.002" integrator="implicitfast"/>
  <worldbody>
    <body name="link1" pos="0 0 0.0925">
      <joint name="q1" axis="0 0 1" armature="0.002" damping="0.05"/>
      <joint name="q2" axis="0 1 0" armature="0.002" damping="0.05"/>
      <geom type="capsule" fromto="0 0 0 0 0 0.12" size="0.02" mass="0.1"/>
      <body name="link2" pos="0 0 0.12">
        <joint name="q3" axis="0 1 0" armature="0.002" damping="0.05"/>
        <geom type="capsule" fromto="0 0 0 0 0 0.13" size="0.018" mass="0.08"/>
        <site name="tool0" pos="0 0 0.23"/>
      </body>
    </body>
  </worldbody>
</mujoco>
"""


# --8<-- [start:stale]
def stale(h=0.002, v=1.0):
    """After mj_step, qpos is already at t + h while xpos still belongs to t. Returns the gap (m)."""
    m = mujoco.MjModel.from_xml_string(f"""<mujoco><option timestep="{h}" gravity="0 0 0"/><worldbody>
        <body name="b"><freejoint/><geom size="0.1"/></body></worldbody></mujoco>""")
    d = mujoco.MjData(m)
    d.qvel[0] = v
    for _ in range(10):
        mujoco.mj_step(m, d)
    after_step = d.qpos[0] - d.body("b").xpos[0]
    mujoco.mj_kinematics(m, d)                           # refresh the poses only
    return after_step, d.qpos[0] - d.body("b").xpos[0]
# --8<-- [end:stale]


# --8<-- [start:jac]
def jacobian(q, site="tool0"):
    """6 x nv Jacobian of a site (world axes, linear part first) and the same by finite differences."""
    m = mujoco.MjModel.from_xml_string(ARM)
    d = mujoco.MjData(m)
    d.qpos[:] = q
    mujoco.mj_kinematics(m, d)
    mujoco.mj_comPos(m, d)                               # mj_jac needs both, not only the kinematics
    jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
    mujoco.mj_jacSite(m, d, jp, jr, m.site(site).id)
    p0, eps, num = d.site(site).xpos.copy(), 1e-6, np.zeros((3, m.nv))
    for k in range(m.nv):
        dq = np.zeros(m.nv)
        dq[k] = eps
        d.qpos[:] = q
        mujoco.mj_integratePos(m, d.qpos, dq, 1)         # q (+) dq: also right for free and ball joints
        mujoco.mj_kinematics(m, d)
        num[:, k] = (d.site(site).xpos - p0) / eps
    return np.vstack([jp, jr]), num


def hold_with_jacobian(q, force):
    """Torques that hold gravity and push the tool with `force` (N, world axes): tau = g(q) + J^T F."""
    m = mujoco.MjModel.from_xml_string(ARM)
    d = mujoco.MjData(m)
    d.qpos[:] = q
    mujoco.mj_forward(m, d)
    jp = np.zeros((3, m.nv))
    mujoco.mj_jacSite(m, d, jp, None, m.site("tool0").id)
    return d.qfrc_bias.copy(), jp.T @ np.asarray(force, float)
# --8<-- [end:jac]


ROOM = """
<mujoco>
  <visual><map znear="0.02" zfar="20"/><global offwidth="640" offheight="480"/></visual>
  <statistic extent="1" center="0 0 0"/>
  <worldbody>
    <light pos="0 0 3"/>
    <geom name="wall_east" type="box" pos="2.05 0 0.5" size="0.05 2 0.5"/>
    <geom name="wall_north" type="box" pos="0 1.55 0.5" size="2 0.05 0.5"/>
    <geom name="ball" type="sphere" pos="1 -0.3 0.3" size="0.1" rgba="0.9 0.2 0.1 1"/>
    <body name="robot"><geom name="hull" type="cylinder" pos="0 0 0.3" size="0.05 0.03" group="2"/>
      <site name="laser" pos="0 0 0.3"/>
      <camera name="cam" pos="0 0 0.3" xyaxes="0 -1 0 0 0 1" fovy="43.6028"/></body>
  </worldbody>
</mujoco>
"""


# --8<-- [start:ray]
def ray_scan(bins=360, reach=8.0):
    """One 2D scan from the site `laser`; returns (angles, one call per ray, one call for all rays)."""
    m = mujoco.MjModel.from_xml_string(ROOM)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    origin, rot = d.site("laser").xpos, d.site("laser").xmat.reshape(3, 3)
    a = np.arange(bins) * 2 * np.pi / bins
    rays = np.stack([np.cos(a), np.sin(a), 0 * a], 1) @ rot.T            # unit vectors in world axes
    world_only = np.array([1, 0, 0, 0, 0, 0], np.uint8)                  # group 0; the robot is in group 2
    geom = np.zeros(1, np.int32)
    single = np.array([mujoco.mj_ray(m, d, origin, v, world_only, 1, -1, geom) for v in rays])
    hit, many = np.zeros(bins, np.int32), np.zeros(bins)
    mujoco.mj_multiRay(m, d, origin, rays.ravel(), world_only, 1, -1, hit, many, None, bins, reach)
    return a, single, many
# --8<-- [end:ray]


# --8<-- [start:pixels]
def look(camera="cam", width=640, height=480):
    """RGB, depth (m, along the optical axis) and segmentation (geom id per pixel) of the same instant."""
    m = mujoco.MjModel.from_xml_string(ROOM)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    with mujoco.Renderer(m, height, width) as r:
        r.update_scene(d, camera=camera)
        rgb = r.render()
        r.enable_depth_rendering()
        depth = r.render()
        r.disable_depth_rendering()
        r.enable_segmentation_rendering()
        label = r.render()                                               # (id, type) per pixel, -1: background
        r.disable_segmentation_rendering()
    geom = np.where(label[..., 1] == int(mujoco.mjtObj.mjOBJ_GEOM), label[..., 0], -1)
    return m, d, rgb, depth, geom


def project(m, d, point, camera="cam", width=640, height=480):
    """World point -> (u, v, depth) with u right, v down, pixel centres at whole numbers."""
    k = m.camera(camera).id
    x, y, z = d.cam_xmat[k].reshape(3, 3).T @ (np.asarray(point) - d.cam_xpos[k])       # MuJoCo: looks along -z
    f = height / 2 / math.tan(math.radians(m.cam_fovy[k]) / 2)
    return (width - 1) / 2 + f * x / -z, (height - 1) / 2 - f * y / -z, -z
# --8<-- [end:pixels]


# --8<-- [start:speed]
def step_rates(seconds=0.5):
    """Steps per second: one mj_step per Python call, 50 per call, 4 threads with their own MjData."""
    m = mujoco.MjModel.from_xml_string(ARM)

    def run(nstep, out, k):
        d, n, t0 = mujoco.MjData(m), 0, time.perf_counter()
        while time.perf_counter() - t0 < seconds:
            mujoco.mj_step(m, d, nstep)
            n += nstep
        out[k] = n / (time.perf_counter() - t0)
    one, block, four = [0], [0], [0] * 4
    run(1, one, 0)
    run(50, block, 0)
    pool = [threading.Thread(target=run, args=(50, four, k)) for k in range(4)]
    for t in pool:
        t.start()
    for t in pool:
        t.join()
    return one[0], block[0], sum(four)
# --8<-- [end:speed]


def camera_load(threaded, seconds=2.0, rate=30):
    """RTF of the demo robot with a 640 x 480 RGB-D camera at `rate` Hz (simulated time)."""
    from mujoco_ros2_bridge_template import DEMO, CameraThread, Pacer, World
    w = World(mujoco.MjModel.from_xml_string(DEMO))
    cam, every = CameraThread(w.m, "front", lambda *a: None), round(100 / rate)
    ready = threading.Event()
    if threaded:
        cam.publish = lambda *a: ready.set()
        cam.start()
        cam.offer(0, w.d)
        ready.wait(20)                                   # GL start-up does not count
        cam.frames = 0
        render = lambda: cam.offer(w.time, w.d)
    else:
        r = mujoco.Renderer(w.m, 480, 640)

        def render():
            r.update_scene(w.d, camera="front")
            r.render()
            r.enable_depth_rendering()
            r.render()
            r.disable_depth_rendering()
            cam.frames += 1
        render()
        cam.frames = 0
    pace, k, worst, last = Pacer(w.time), 0, 0.0, time.perf_counter()
    t0, s0 = last, w.time
    while time.perf_counter() - t0 < seconds:
        w.tick()
        k += 1
        if k % every == 0:
            render()
        pace.wait(w.time)
        now = time.perf_counter()
        worst, last = max(worst, now - last), now
    wall = time.perf_counter() - t0
    if threaded:
        cam.stop = True
        cam.join()
    else:
        r.close()
    return (w.time - s0) / wall, cam.frames / wall, worst


# ---------------------------------------------------------------- demo
def show_stale():
    a, b = stale()
    print(f"1 m/s, h = 2 ms: qpos - xpos = {a * 1e3:.3f} mm after mj_step, {b * 1e3:.3f} mm after mj_kinematics")


def show_jac():
    q = [0.3, 0.6, 0.9]
    j, num = jacobian(q)
    print("J =\n", np.round(j, 4), "\nlargest difference to finite differences", np.abs(j[:3] - num).max())
    g, push = hold_with_jacobian(q, (0, 0, -5))
    print("gravity torque", np.round(g, 4), " J^T F for 5 N downwards", np.round(push, 4))


def show_ray():
    a, one, many = ray_scan()
    for deg in (0, 45, 90, 180, 343):
        print(f"{deg:4d} deg: mj_ray {one[deg]:.4f}  mj_multiRay {many[deg]:.4f}")


def show_pixels():
    m, d, rgb, depth, geom = look()
    ball = m.geom("ball").id
    v, u = np.nonzero(geom == ball)
    print("ball projects to (u, v, z)", np.round(project(m, d, m.geom("ball").pos), 2),
          " centre of its pixels", (u.mean().round(2), v.mean().round(2)), " depth there", depth[v.min():v.max()+1, u.min():u.max()+1].min().round(4))
    print("wall straight ahead: depth", depth[240, 320].round(4), " at the image border", depth[240, 5].round(4))


def show_speed():
    print("steps/s: one per call %.0f, 50 per call %.0f, 4 threads %.0f" % step_rates())


def show_threads():
    for threaded in (False, True):
        rtf, fps, worst = camera_load(threaded)
        print(f"render thread {threaded}: RTF {rtf:.2f}, {fps:.1f} frames/s, longest tick {worst * 1e3:.0f} ms")


PARTS = {"stale": show_stale, "jac": show_jac, "ray": show_ray, "pixels": show_pixels, "speed": show_speed,
         "threads": show_threads}

if __name__ == "__main__":
    for name in sys.argv[1:] or PARTS:
        print(f"== {name}")
        PARTS[name]()
