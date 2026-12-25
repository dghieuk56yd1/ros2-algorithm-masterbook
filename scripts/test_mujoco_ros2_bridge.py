"""Tests of mujoco_ros2_bridge_template.py, mujoco_api_lab.py, mujoco_robots.py, mujoco_min.cpp (no ROS needed)."""
import math
import os
import pathlib
import shutil
import subprocess
import time
import xml.etree.ElementTree as ET

import numpy as np
import pytest

os.environ.setdefault("MUJOCO_GL", "egl")               # read by mujoco while it is imported
mujoco = pytest.importorskip("mujoco")
import mujoco_api_lab as api
import mujoco_ros2_bridge_template as br

HERE = pathlib.Path(__file__).resolve().parent
REFS = HERE.parents[1] / "_references"


def world():
    return br.World(mujoco.MjModel.from_xml_string(br.DEMO))


def can_render():
    try:
        with mujoco.Renderer(mujoco.MjModel.from_xml_string(api.ROOM), 32, 32):
            return True
    except Exception:                                   # no EGL or OSMesa library on this machine
        return False


needs_gl = pytest.mark.skipif(not can_render(), reason="no offscreen OpenGL")


# ---- the bridge without ROS
def test_drives_and_odometry_follows_the_truth():
    odom, truth, scans, _, speed = br.check(camera=False)
    assert scans == 25 and speed > 5
    assert np.abs(odom[:2] - truth[:2]).max() < 0.02 and abs(odom[2] - truth[2]) < 0.03
    assert truth[2] == pytest.approx(2.5, abs=0.08)                              # 0.5 rad/s for 5 s


def test_watchdog_stops_the_robot_and_limits_hold():
    w = world()
    w.cmd_vel(9, 0)
    assert w.wanted[w.LEFT] == pytest.approx(0.40 / 0.055)
    while w.time < 0.45:
        w.tick()
    assert w.d.qvel[0] > 0.3
    while w.time < 1.5:
        w.tick()
    assert abs(w.d.qvel[0]) < 0.01


def test_scan_is_exact_when_standing_and_skewed_when_turning():
    w = world()
    scans = []
    while len(scans) < 3:
        done = w.tick()
        if done:
            scans.append(done)
    assert [t for t, _ in scans] == pytest.approx([0, 0.2, 0.4])
    r = scans[-1][1]
    assert r[0] == pytest.approx(2.0 - 0.128, abs=2e-3) and r[180] == pytest.approx(2.0 + 0.128, abs=2e-3)
    assert r[90] == pytest.approx(2.0, abs=2e-3)
    while w.time < 2.0:                                                          # turn on the spot at 3 rad/s
        w.cmd_vel(0, 3)
        w.tick()
    before = w.d.qpos[3:7].copy()
    done = None
    while done is None:
        w.cmd_vel(0, 3)
        done = w.tick()
    turned = 2 * math.acos(min(1, abs(before @ w.d.qpos[3:7])))
    assert turned > 0.4                                                          # half a radian within one scan


def test_encoder_is_quantised():
    w = world()
    assert (2 * math.pi / w.TICKS_PER_REV * w.RADIUS) == pytest.approx(0.432e-3, abs=1e-6)
    w.d.joint(w.LEFT).qpos[0] = 0.0078
    assert w.ticks()[0] == 0
    w.d.joint(w.LEFT).qpos[0] = 0.0079
    assert w.ticks()[0] == 1


def test_reset_keeps_time_running_forward():
    w = world()
    for _ in range(30):
        w.cmd_vel(0.3, 0)
        w.tick()
    t = w.time
    w.reset()
    assert w.time == pytest.approx(t) and np.abs(w.d.qpos[:2]).max() == 0 and np.abs(w.odom).max() == 0
    w.tick()
    assert w.time > t


def test_imu_measures_specific_force():
    w = world()
    while w.time < 1:
        w.tick()
    assert w.d.sensor("imu_accel").data == pytest.approx([0, 0, 9.81], abs=0.02)


def test_pacer_reports_the_real_time_factor():
    pace, t, t0 = br.Pacer(0.0, speed=2.0), 0.0, time.perf_counter()
    while pace.rtf is None:
        t += 0.01
        pace.wait(t)
    assert pace.rtf == pytest.approx(2, abs=0.05) and time.perf_counter() - t0 == pytest.approx(1, abs=0.1)


# ---- the API lab
def test_xpos_is_one_step_late():
    after, fresh = api.stale(0.002, 1.0)
    assert after == pytest.approx(0.002) and fresh == pytest.approx(0, abs=1e-12)


def test_jacobian_matches_finite_differences():
    for q in ([0, 0, 0], [0.3, 0.6, 0.9], [-1, 1.2, -0.7]):
        j, num = api.jacobian(q)
        assert np.abs(j[:3] - num).max() < 1e-6


def test_multi_ray_equals_single_rays_and_geometry():
    a, one, many = api.ray_scan()
    assert many == pytest.approx(one)
    assert many[0] == pytest.approx(2) and many[90] == pytest.approx(1.5) and many[45] == pytest.approx(1.5 * 2**0.5)
    assert many[180] == -1                                                       # no wall in the west


@needs_gl
def test_pixels_depth_and_labels_agree_with_the_pinhole_model():
    m, d, rgb, depth, geom = api.look()
    ball = m.geom("ball").id
    v, u = np.nonzero(geom == ball)
    # a sphere off the axis is seen as an ellipse whose centre is not the projected centre
    alpha, beta = math.atan2(0.3, 1.0), math.asin(0.1 / math.hypot(1.0, 0.3))
    centre = 319.5 + 600 * (math.tan(alpha + beta) + math.tan(alpha - beta)) / 2
    assert u.mean() == pytest.approx(centre, abs=0.1) and v.mean() == pytest.approx(239.5, abs=0.1)
    pu, pv, pz = api.project(m, d, m.geom("ball").pos)
    assert (pu, pv, pz) == pytest.approx((499.5, 239.5, 1.0), abs=1e-3)
    assert depth[240, 320] == pytest.approx(2, abs=1e-3) and depth[240, 5] == pytest.approx(2, abs=1e-3)
    assert br.intrinsics(m, 0, 640, 480) == pytest.approx((600, 319.5, 239.5), abs=1e-3)


@needs_gl
def test_camera_thread_does_not_slow_down_physics():
    images = []
    w = world()
    cam = br.CameraThread(w.m, "front", lambda t, rgb, depth: images.append((t, rgb.shape, depth.copy())), 160, 120)
    cam.start()
    end = time.perf_counter() + 30
    while len(images) < 3 and time.perf_counter() < end:
        w.tick()
        cam.offer(w.time, w.d)
        time.sleep(0.005)
    cam.stop = True
    cam.join()
    stamps = [t for t, _, _ in images]
    assert len(stamps) >= 3 and stamps == sorted(stamps) and images[0][1] == (120, 160, 3)
    assert images[0][2][60, 80] == pytest.approx(2.0 - 0.235, abs=0.01)           # east wall minus camera offset


# ---- the robots of _references
def expand(package, path, **args):
    xacro = pytest.importorskip("xacro")
    source = REFS / package / "ros2_ws/src" / path
    if not source.exists():
        pytest.skip("no _references")
    folder = source.parents[1]
    text = source.read_text(encoding="utf-8").replace(f"$(find {folder.name})", str(folder))
    doc = xacro.parse(text)
    xacro.process_doc(doc, mappings=args)
    return doc.toprettyxml()


def test_repo_a_runs_in_the_bridge():
    import mujoco_robots
    urdf = expand("esp32-4wd-amr-ros2-humble", "amr_description/urdf/amr_3wd.urdf.xacro")
    model = mujoco_robots.amr(urdf).compile()
    assert model.body_subtreemass[0] == pytest.approx(1.234)
    odom, truth, scans, _, _ = br.check(camera=False, model=model)
    assert scans == 25 and np.abs(odom[:2] - truth[:2]).max() < 0.02 and truth[2] == pytest.approx(2.45, abs=0.08)


def test_repo_c_camera_looks_along_its_optical_frame_and_servos_hold():
    import mujoco_robots
    urdf = expand("esp32-eye-in-hand-arm-ros2-humble", "arm_description/urdf/arm.urdf.xacro", use_mock_hardware="true")
    model = mujoco_robots.arm(urdf).compile()
    w = br.World(model)
    w.joint_command(["joint2", "joint3"], [0.5, 0.8])
    while w.time < 2:
        w.tick()
    q = dict(zip(w.names, w.d.qpos[w.qadr]))
    assert q["joint2"] == pytest.approx(0.5, abs=0.02) and q["joint3"] == pytest.approx(0.8, abs=0.02)
    cam, site = w.d.camera("wrist").xmat.reshape(3, 3), w.d.site("camera_optical_frame").xmat.reshape(3, 3)
    assert cam == pytest.approx(site @ np.diag([1, -1, -1]), abs=1e-6)           # half a turn about x
    assert br.intrinsics(model, 0, 640, 480)[0] == pytest.approx(600, abs=1e-3)


def test_launch_file_swaps_only_the_hardware_plugin():
    text = (HERE / "mujoco_ros2_control.launch.py").read_text(encoding="utf-8")
    space = {"ET": ET}
    exec(text.split("# --8<-- [start:swap]")[1].split("# --8<-- [end:swap]")[0], space)
    urdf = expand("esp32-eye-in-hand-arm-ros2-humble", "arm_description/urdf/arm.urdf.xacro", use_mock_hardware="true")
    root = ET.fromstring(space["with_mujoco"](urdf, "/tmp/arm.xml", "true"))
    assert root.findtext("ros2_control/hardware/plugin") == "mujoco_ros2_control/MujocoSystemInterface"
    assert [j.get("name") for j in root.findall("ros2_control/joint")][:2] == ["joint1", "joint2"]
    bare = ET.fromstring(space["with_mujoco"]("<robot name='r'><link name='l'/></robot>", "/tmp/x.xml", "true"))
    assert [c.get("name") for c in bare.findall("ros2_control/joint/command_interface")] == ["velocity"] * 2


# ---- C++
def test_cpp_program_gives_the_same_numbers(tmp_path):
    root = pathlib.Path(mujoco.__file__).parent
    libs = sorted(root.glob("libmujoco.so.*")) or sorted(root.parent.glob("mujoco*/libmujoco.so.*"))
    include = next(iter(root.parent.glob("mujoco*/include/mujoco/mujoco.h")), None)
    if shutil.which("g++") is None or not libs or include is None:
        pytest.skip("no compiler or no headers in the wheel")
    exe, xml = tmp_path / "mujoco_min", tmp_path / "demo.xml"
    xml.write_text(br.DEMO)
    subprocess.run(["g++", "-std=c++17", "-O2", str(HERE / "mujoco_min.cpp"), f"-I{include.parents[1]}",
                    f"-L{libs[0].parent}", f"-l:{libs[0].name}", f"-Wl,-rpath,{libs[0].parent}", "-o", str(exe)], check=True)
    out = subprocess.run([str(exe), str(xml), "left_wheel_joint", "5.0", "1.0"], check=True, capture_output=True,
                         text=True).stdout.split()
    m = mujoco.MjModel.from_xml_string(br.DEMO)
    d = mujoco.MjData(m)
    d.ctrl[0] = 5
    while d.time < 1.0:
        mujoco.mj_step(m, d)
    assert float(out[out.index("q") + 1]) == pytest.approx(d.joint("left_wheel_joint").qpos[0], abs=1e-6)
    assert subprocess.run([str(exe), str(xml), "nope", "1", "1"], capture_output=True).returncode == 1
