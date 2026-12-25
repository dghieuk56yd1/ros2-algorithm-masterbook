"""MuJoCo <-> ROS 2 Humble bridge: one node that replaces the firmware of a robot by a simulation.

Publishes  /clock /joint_states /odom /tf /ground_truth /imu/data /scan /camera/... /sim/rtf
Subscribes /cmd_vel (diff drive) and /joint_commands (every other actuator); service ~/reset
Whatever the MJCF does not contain (wheels, lidar site, IMU sensors, camera) is simply not published.

Needs mujoco (tested 3.17.0 on Humble, 4.2.0) and numpy < 2; World and CameraThread work without ROS.
Usage: MUJOCO_GL=egl python3 mujoco_ros2_bridge_template.py --ros-args -p model:=robot.xml
       python3 mujoco_ros2_bridge_template.py --check        # no ROS: drives 5 s, prints the real-time factor
"""
import array
import math
import sys
import threading
import time

import mujoco
import numpy as np

# Same names and numbers as repo A: robot_config.h (radius, separation, limits, ticks, timeouts, lidar)
DEMO = """
<mujoco model="amr_demo">
  <option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <visual><global offwidth="640" offheight="480"/></visual>
  <default>
    <default class="robot"><geom group="2" rgba="0.2 0.4 0.8 1"/></default>
    <default class="wheel">
      <geom type="ellipsoid" size="0.055 0.055 0.02" euler="90 0 0" mass="0.05" group="2"
            friction="0.9 0.005 0.0001" condim="4" solref="0.01 1"/>
      <joint axis="0 1 0" damping="0.01" armature="0.002"/>
    </default>
  </default>
  <worldbody>
    <light pos="0 0 3" dir="0 0 -1"/>
    <geom name="floor" type="plane" size="4 4 0.1" rgba="0.7 0.7 0.7 1"/>
    <geom name="east" type="box" pos="2.05 0 0.25" size="0.05 2 0.25"/>
    <geom name="west" type="box" pos="-2.05 0 0.25" size="0.05 2 0.25"/>
    <geom name="north" type="box" pos="0 2.05 0.25" size="2 0.05 0.25"/>
    <geom name="south" type="box" pos="0 -2.05 0.25" size="2 0.05 0.25"/>
    <geom name="column" type="cylinder" pos="1.2 0.6 0.25" size="0.1 0.25" rgba="0.9 0.3 0.1 1"/>
    <body name="base_footprint" childclass="robot">
      <freejoint name="root"/>
      <geom type="box" pos="0.092 0 0.0825" size="0.14 0.09 0.0475" mass="1.1"/>
      <geom type="sphere" pos="0.18 0 0.016" size="0.016" mass="0.03" condim="1" priority="1"/>
      <site name="laser_frame" pos="0.128 0 0.1475"/>
      <site name="imu_link" pos="0 0 0.08"/>
      <camera name="front" pos="0.235 0 0.1" xyaxes="0 -1 0 0 0 1" fovy="58"/>
      <body name="left_wheel_link" pos="0 0.1115 0.055">
        <joint name="left_wheel_joint" class="wheel"/> <geom class="wheel"/>
      </body>
      <body name="right_wheel_link" pos="0 -0.1115 0.055">
        <joint name="right_wheel_joint" class="wheel"/> <geom class="wheel"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <velocity name="left_wheel_joint" joint="left_wheel_joint" kv="2" ctrlrange="-15 15" forcerange="-0.6 0.6"/>
    <velocity name="right_wheel_joint" joint="right_wheel_joint" kv="2" ctrlrange="-15 15" forcerange="-0.6 0.6"/>
  </actuator>
  <sensor>
    <gyro name="imu_gyro" site="imu_link"/>
    <accelerometer name="imu_accel" site="imu_link"/>
    <framequat name="imu_quat" objtype="site" objname="imu_link"/>
  </sensor>
</mujoco>
"""


# --8<-- [start:world]
class World:
    """The physics side: no ROS here. One tick = `nstep` physics steps, then the sensors that are due."""
    LEFT, RIGHT, RADIUS, SEPARATION = "left_wheel_joint", "right_wheel_joint", 0.055, 0.223
    TICKS_PER_REV, V_MAX, W_MAX, CMD_TIMEOUT = 800, 0.40, 3.0, 0.5            # encoder, m/s, rad/s, s
    BINS, SCAN_PERIOD, RANGE_MIN, RANGE_MAX = 360, 0.2, 0.12, 8.0             # lidar: rays, s, m, m

    def __init__(self, model, tick=0.01):
        self.m, self.d = model, mujoco.MjData(model)
        self.nstep = max(1, round(tick / model.opt.timestep))
        self.lock = threading.Lock()                         # guards the commands only, never the physics
        one_dof = (int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE))
        self.hinges = [j for j in range(model.njnt) if model.jnt_type[j] in one_dof]
        self.names = [model.joint(j).name for j in self.hinges]
        self.qadr, self.vadr = model.jnt_qposadr[self.hinges], model.jnt_dofadr[self.hinges]
        self.act = {model.actuator(i).name: i for i in range(model.nu)}
        self.drive = self.LEFT in self.act and self.RIGHT in self.act
        self.lidar, self.base = self._id("SITE", "laser_frame"), self._id("BODY", "base_footprint")
        self.imu = self._id("SENSOR", "imu_gyro") >= 0
        a = np.arange(self.BINS) * 2 * np.pi / self.BINS
        self.rays = np.stack([np.cos(a), np.sin(a), 0 * a], 1)
        self.only_world = np.array([1, 0, 0, 0, 0, 0], np.uint8)   # the robot's own geoms are in groups 2 and 3
        self.wanted, self.cmd_time, self.offset = {}, -1e9, 0.0
        self.reset()

    def _id(self, kind, name):
        return mujoco.mj_name2id(self.m, getattr(mujoco.mjtObj, "mjOBJ_" + kind), name)

    def reset(self):
        """Back to the start pose, but the clock must never run backwards: TF buffers would be cleared."""
        self.offset += self.d.time
        mujoco.mj_resetData(self.m, self.d)
        mujoco.mj_forward(self.m, self.d)
        self.odom, self.odom_ticks, self.twist = np.zeros(3), self.ticks(), (0.0, 0.0)
        self.ranges, self.beam, self.scan_start = np.full(self.BINS, np.inf), 0, self.time

    @property
    def time(self):
        return self.offset + self.d.time

    def cmd_vel(self, v, w):
        v, w = np.clip(v, -self.V_MAX, self.V_MAX), np.clip(w, -self.W_MAX, self.W_MAX)
        half = w * self.SEPARATION / 2
        with self.lock:
            self.wanted.update({self.LEFT: (v - half) / self.RADIUS, self.RIGHT: (v + half) / self.RADIUS})
            self.cmd_time = self.time

    def joint_command(self, names, values):
        with self.lock:
            self.wanted.update({n: v for n, v in zip(names, values) if n in self.act})

    def tick(self):
        """Advance by one tick; return the finished lidar scan (start time, ranges) or None."""
        with self.lock:
            if self.drive and self.time - self.cmd_time > self.CMD_TIMEOUT:      # same watchdog as the firmware
                self.wanted.update({self.LEFT: 0.0, self.RIGHT: 0.0})
            for name, value in self.wanted.items():
                self.d.ctrl[self.act[name]] = value
        mujoco.mj_step(self.m, self.d, self.nstep)                # releases the GIL while it runs
        if self.drive:
            self.integrate_odometry()
        return self.sweep() if self.lidar >= 0 else None
    # --8<-- [end:world]

    # --8<-- [start:sensors]
    def ticks(self):
        """What the two encoders have counted: whole ticks, like the real robot."""
        if not self.drive:
            return np.zeros(2)
        q = [self.d.joint(n).qpos[0] for n in (self.LEFT, self.RIGHT)]
        return np.floor(np.array(q) * self.TICKS_PER_REV / (2 * np.pi))

    def integrate_odometry(self):
        now = self.ticks()
        left, right = (now - self.odom_ticks) * 2 * np.pi / self.TICKS_PER_REV * self.RADIUS
        self.odom_ticks = now
        ds, dyaw, dt = (left + right) / 2, (right - left) / self.SEPARATION, self.nstep * self.m.opt.timestep
        x, y, yaw = self.odom
        self.odom[:] = x + ds * math.cos(yaw + dyaw / 2), y + ds * math.sin(yaw + dyaw / 2), yaw + dyaw
        self.twist = (0.9 * self.twist[0] + 0.1 * ds / dt, 0.9 * self.twist[1] + 0.1 * dyaw / dt)

    def sweep(self):
        """Cast only the rays whose turn it is, so that a moving robot gets a distorted scan like a real one."""
        end = min(self.BINS, int((self.time - self.scan_start) / self.SCAN_PERIOD * self.BINS + 1e-6))
        n = end - self.beam
        if n > 0:
            rot = self.d.site_xmat[self.lidar].reshape(3, 3)
            rays, hit, dist = self.rays[self.beam:end] @ rot.T, np.zeros(n, np.int32), np.zeros(n)
            mujoco.mj_multiRay(self.m, self.d, self.d.site_xpos[self.lidar], rays.ravel(), self.only_world, 1, -1,
                               hit, dist, None, n, self.RANGE_MAX)
            bad = (hit < 0) | (dist < self.RANGE_MIN) | (dist > self.RANGE_MAX)
            self.ranges[self.beam:end] = np.where(bad, np.inf, dist)            # REP 117: no echo is +inf
            self.beam = end
        if self.beam < self.BINS:
            return None
        done = self.scan_start, self.ranges.copy()
        self.beam, self.scan_start = 0, self.scan_start + self.SCAN_PERIOD
        return done
    # --8<-- [end:sensors]


# --8<-- [start:camera]
def intrinsics(model, cam, width, height):
    """(f, cx, cy) in pixels, OpenCV convention: the centre of the top left pixel is (0, 0)."""
    f = height / 2 / math.tan(math.radians(model.cam_fovy[cam]) / 2)
    return f, (width - 1) / 2, (height - 1) / 2


class CameraThread(threading.Thread):
    """Renders the newest snapshot in its own thread and drops the ones it has no time for."""

    def __init__(self, model, camera, publish, width=640, height=480):
        super().__init__(daemon=True)
        self.m, self.camera, self.publish, self.size = model, camera, publish, (height, width)
        self.far = model.vis.map.zfar * model.stat.extent
        self.fresh, self.lock, self.snap, self.stop, self.frames = threading.Event(), threading.Lock(), None, False, 0

    def offer(self, stamp, d):
        """Called by the physics thread: copy a few numbers and return at once."""
        with self.lock:
            self.snap = stamp, d.qpos.copy(), d.mocap_pos.copy(), d.mocap_quat.copy()
        self.fresh.set()

    def run(self):
        d = mujoco.MjData(self.m)                                    # private copy: physics never waits for us
        with mujoco.Renderer(self.m, *self.size) as renderer:        # the GL context belongs to this thread
            while not self.stop:
                if not self.fresh.wait(0.1):
                    continue
                self.fresh.clear()
                with self.lock:
                    stamp, d.qpos[:], d.mocap_pos[:], d.mocap_quat[:] = self.snap
                mujoco.mj_kinematics(self.m, d)
                mujoco.mj_comPos(self.m, d)                          # lights and cameras may track a centre of mass
                mujoco.mj_camlight(self.m, d)
                renderer.update_scene(d, camera=self.camera)
                rgb = renderer.render()
                renderer.enable_depth_rendering()
                depth = renderer.render().copy()                     # metres along the optical axis
                depth[depth > 0.99 * self.far] = np.inf              # REP 118: nothing seen is +inf
                renderer.disable_depth_rendering()
                self.frames += 1
                self.publish(stamp, rgb, depth)
# --8<-- [end:camera]


# --8<-- [start:pace]
class Pacer:
    """Sleep so that simulated time follows the wall clock; measure the real-time factor (RTF)."""

    def __init__(self, sim_time, speed=1.0, max_debt=0.1):
        self.speed, self.max_debt = speed, max_debt                  # speed 0: as fast as possible
        self.wall0, self.sim0 = time.perf_counter(), sim_time
        self.mark, self.rtf = (self.wall0, sim_time), None

    def wait(self, sim_time):
        now = time.perf_counter()
        if self.speed > 0:
            ahead = (sim_time - self.sim0) / self.speed - (now - self.wall0)
            if ahead > 0:
                time.sleep(ahead)
            elif ahead < -self.max_debt:                             # too slow: forget the debt, do not race later
                self.wall0, self.sim0 = now, sim_time
        now = time.perf_counter()
        if now - self.mark[0] >= 1.0:
            self.rtf = (sim_time - self.mark[1]) / (now - self.mark[0])
            self.mark = now, sim_time
            return True
        return False
# --8<-- [end:pace]


# --8<-- [start:node]
def make_node(rclpy):
    """The ROS side. Imported lazily so that World can be tested on a machine without ROS."""
    from builtin_interfaces.msg import Time
    from geometry_msgs.msg import TransformStamped, Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan
    from std_msgs.msg import Float32
    from std_srvs.srv import Trigger
    from tf2_ros import TransformBroadcaster

    def stamp(t):
        ns = round(t * 1e9)
        return Time(sec=ns // 10**9, nanosec=ns % 10**9)

    class Bridge(Node):
        def __init__(self):
            super().__init__("mujoco_bridge")
            path = self.declare_parameter("model", "").value
            speed = self.declare_parameter("speed", 1.0).value
            self.cam_name = self.declare_parameter("camera", "front").value
            self.cam_every = round(100 / self.declare_parameter("camera_rate", 15.0).value)
            model = mujoco.MjModel.from_xml_path(path) if path else mujoco.MjModel.from_xml_string(DEMO)
            self.w, self.pace = World(model), Pacer(0.0, speed)
            self.pub_clock = self.create_publisher(Clock, "/clock", 10)
            self.pub_joint = self.create_publisher(JointState, "/joint_states", 10)
            self.pub_rtf = self.create_publisher(Float32, "/sim/rtf", 10)
            if self.w.drive:
                self.pub_odom = self.create_publisher(Odometry, "/odom", 10)
                self.pub_truth = self.create_publisher(Odometry, "/ground_truth", 10)
                self.tf = TransformBroadcaster(self)
                self.create_subscription(Twist, "/cmd_vel", lambda c: self.w.cmd_vel(c.linear.x, c.angular.z), 10)
            if self.w.lidar >= 0:
                self.pub_scan = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
            if self.w.imu:
                self.pub_imu = self.create_publisher(Imu, "/imu/data", qos_profile_sensor_data)
            self.create_subscription(JointState, "/joint_commands", self.on_joints, 10)
            self.create_service(Trigger, "~/reset", self.on_reset)
            self.reset_wanted, self.running, self.cam = False, True, None
            if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, self.cam_name) >= 0:
                self.pub_rgb = self.create_publisher(Image, "/camera/image_raw", 2)      # reliable: 1 MB = 15 packets
                self.pub_depth = self.create_publisher(Image, "/camera/depth/image_raw", 2)
                self.pub_info = self.create_publisher(CameraInfo, "/camera/camera_info", qos_profile_sensor_data)
                self.cam = CameraThread(model, self.cam_name, self.send_images)
                self.cam.start()
            self.physics = threading.Thread(target=self.loop, daemon=True)
            self.physics.start()

        # ---- inputs: called by the executor thread, they only leave a note for the physics thread
        def on_joints(self, msg):
            self.w.joint_command(msg.name, msg.position or msg.velocity or msg.effort)

        def on_reset(self, _, response):
            self.reset_wanted = True
            response.success = True
            return response

        # ---- the physics thread: the only one that touches World.d
        def loop(self):
            k = 0
            while self.running:
                if self.reset_wanted:
                    self.reset_wanted = False
                    self.w.reset()
                scan = self.w.tick()
                k += 1
                now = self.w.time                                       # qpos, qvel belong to this instant
                before = stamp(now - self.w.m.opt.timestep)             # xpos, sensordata: one step older
                self.pub_clock.publish(Clock(clock=stamp(now)))
                if scan is not None:
                    self.send_scan(*scan)
                if self.w.imu:
                    self.send_imu(before)
                if k % 2 == 0:                                          # 50 Hz
                    self.send_joints(stamp(now))
                    if self.w.drive:
                        self.send_odometry(stamp(now))
                if self.cam is not None and k % self.cam_every == 0:
                    self.cam.offer(now, self.w.d)
                if self.pace.wait(now):
                    self.pub_rtf.publish(Float32(data=self.pace.rtf))

        def close(self):
            self.running = False
            self.physics.join()
            if self.cam is not None:
                self.cam.stop = True
                self.cam.join()

        # ---- outputs
        def send_joints(self, t):
            w, msg = self.w, JointState()
            msg.header.stamp, msg.name = t, w.names
            msg.position, msg.velocity = w.d.qpos[w.qadr].tolist(), w.d.qvel[w.vadr].tolist()
            msg.effort = w.d.qfrc_actuator[w.vadr].tolist()
            self.pub_joint.publish(msg)

        def send_odometry(self, t):
            (x, y, yaw), (v, wz) = self.w.odom, self.w.twist
            msg = Odometry(child_frame_id="base_footprint")
            msg.header.stamp, msg.header.frame_id = t, "odom"
            msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
            msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            msg.twist.twist.linear.x, msg.twist.twist.angular.z = float(v), float(wz)
            self.pub_odom.publish(msg)
            tf = TransformStamped(header=msg.header, child_frame_id=msg.child_frame_id)
            tf.transform.translation.x, tf.transform.translation.y = float(x), float(y)
            tf.transform.rotation = msg.pose.pose.orientation
            self.tf.sendTransform(tf)
            p, q = self.w.d.qpos[:3], self.w.d.qpos[3:7]                # free joint: x y z, then w x y z
            truth = Odometry(child_frame_id="base_footprint")
            truth.header.stamp, truth.header.frame_id = t, "world"
            at = truth.pose.pose
            at.position.x, at.position.y, at.position.z = map(float, p)
            at.orientation.w, at.orientation.x, at.orientation.y, at.orientation.z = map(float, q)
            self.pub_truth.publish(truth)

        def send_imu(self, t):
            d, msg = self.w.d, Imu()
            msg.header.stamp, msg.header.frame_id = t, "imu_link"
            q, g, a = (d.sensor(n).data for n in ("imu_quat", "imu_gyro", "imu_accel"))
            o, r, s = msg.orientation, msg.angular_velocity, msg.linear_acceleration
            o.w, o.x, o.y, o.z = map(float, q)
            r.x, r.y, r.z = map(float, g)
            s.x, s.y, s.z = map(float, a)                               # specific force: +9.81 on z at rest
            self.pub_imu.publish(msg)

        def send_scan(self, start, ranges):
            w, msg = self.w, LaserScan()
            msg.header.stamp, msg.header.frame_id = stamp(start), "laser_frame"       # time of the first ray
            msg.angle_min, msg.angle_increment = 0.0, 2 * math.pi / w.BINS
            msg.angle_max = msg.angle_increment * (w.BINS - 1)
            msg.scan_time, msg.time_increment = w.SCAN_PERIOD, w.SCAN_PERIOD / w.BINS
            msg.range_min, msg.range_max = w.RANGE_MIN, w.RANGE_MAX
            msg.ranges = array.array("f", ranges.astype(np.float32).tobytes())
            self.pub_scan.publish(msg)

        def send_images(self, t, rgb, depth):
            """Runs in the camera thread."""
            h, w = depth.shape
            f, cx, cy = intrinsics(self.w.m, self.w.m.camera(self.cam_name).id, w, h)
            info = CameraInfo(width=w, height=h, distortion_model="plumb_bob", d=[0.0] * 5)
            info.k = [f, 0.0, cx, 0.0, f, cy, 0.0, 0.0, 1.0]
            info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
            info.p = [f, 0.0, cx, 0.0, 0.0, f, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
            info.header.stamp, info.header.frame_id = stamp(t), "camera_optical_frame"
            for pub, image, encoding, step in ((self.pub_rgb, rgb, "rgb8", 3 * w), (self.pub_depth, depth, "32FC1", 4 * w)):
                msg = Image(header=info.header, height=h, width=w, encoding=encoding, step=step)
                msg.data = array.array("B", image.tobytes())            # array.array skips the slow per-byte check
                pub.publish(msg)
            self.pub_info.publish(info)

    return Bridge()


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    rclpy.init()
    node = make_node(rclpy)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
# --8<-- [end:node]


def check(seconds=5.0, camera=True, model=None):
    """Drive without ROS: 0.3 m/s and 0.5 rad/s; return (odometry, truth, scans, frames, speed-up)."""
    w, scans = World(model or mujoco.MjModel.from_xml_string(DEMO)), 0
    cam = CameraThread(w.m, "front", lambda *a: None) if camera else None
    if cam:
        cam.start()
    t0 = time.perf_counter()
    while w.time < seconds - 1e-9:
        w.cmd_vel(0.3, 0.5)
        scans += w.tick() is not None
        if cam:
            cam.offer(w.time, w.d)
    wall = time.perf_counter() - t0
    if cam:
        cam.stop = True
        cam.join()
    q = w.d.qpos[3:7]
    truth = np.array([*w.d.qpos[:2], math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2]**2 + q[3]**2))])
    return w.odom, truth, scans, cam.frames if cam else 0, seconds / wall


if __name__ == "__main__":
    if "--check" in sys.argv:
        for camera in (False, True):
            odom, truth, scans, frames, speed = check(camera=camera)
            print(f"camera {camera}: odometry {np.round(odom, 3)}, truth {np.round(truth, 3)}, {scans} scans, "
                  f"{frames} frames, {speed:.0f}x real time")
    else:
        main()
