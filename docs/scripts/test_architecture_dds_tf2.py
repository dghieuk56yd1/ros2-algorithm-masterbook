"""Tests for docs/book/01_architecture_dds_tf2.md.

The geometry tests need numpy only. The DDS, executor, lifecycle and tf2 tests run the real
ROS 2 Humble libraries and are skipped where rclpy is not installed.
"""
import itertools
import math
import os
import sys
import threading
import time
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parent))
import se3_quaternion_slerp as g  # noqa: E402

os.environ.setdefault("ROS_DOMAIN_ID", "83")          # do not talk to a robot by accident
try:
    import rclpy
except ImportError:
    rclpy = None
ros = pytest.mark.skipif(rclpy is None, reason="needs ROS 2 Humble (rclpy)")
RNG = np.random.default_rng(1)
ARM = Path(__file__).parents[2] / "_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src"


# ------------------------------------------------------------------ geometry
def expm(a, terms=40):
    """Matrix exponential from its definition, scaled by 2^-6 and squared back."""
    a, out, term = a / 64.0, np.eye(len(a)), np.eye(len(a))
    for k in range(1, terms):
        term = term @ a / k
        out = out + term
    for _ in range(6):
        out = out @ out
    return out


def random_w(n=200, limit=math.pi - 1e-3):
    for _ in range(n):
        a = RNG.normal(size=3)
        yield a / np.linalg.norm(a) * RNG.uniform(0, limit)


def test_exp_matches_the_matrix_series_and_log_inverts_it():
    for w in random_w():
        r = g.exp_so3(w)
        assert np.allclose(r, expm(g.hat(w)), atol=1e-12)
        assert np.allclose(r.T @ r, np.eye(3), atol=1e-12) and np.linalg.det(r) == pytest.approx(1)
        assert np.allclose(g.log_so3(r), w, atol=1e-9)
        xi = np.concatenate([RNG.normal(size=3), w])
        a = np.zeros((4, 4))
        a[:3, :3], a[:3, 3] = g.hat(w), xi[:3]
        assert np.allclose(g.exp_se3(xi), expm(a), atol=1e-11)
        assert np.allclose(g.log_se3(g.exp_se3(xi)), xi, atol=1e-8)
        assert np.allclose(g.inv_se3(g.exp_se3(xi)) @ g.exp_se3(xi), np.eye(4), atol=1e-12)


@pytest.mark.parametrize("theta", [0.0, 1e-12, 1e-7, 1e-6, 2e-6, 1e-3])
def test_small_angles_do_not_divide_by_zero(theta):
    w = np.array([0.0, 0.6, 0.8]) * theta
    assert np.allclose(g.log_so3(g.exp_so3(w)), w, rtol=1e-6, atol=1e-15)


def test_log_at_pi_where_the_textbook_formula_fails():
    for axis in (np.array([0, 0, 1.0]), np.array([0.6, 0, 0.8]), np.ones(3) / math.sqrt(3)):
        r = 2 * np.outer(axis, axis) - np.eye(3)
        w = g.log_so3(r)
        assert np.linalg.norm(w) == pytest.approx(math.pi)
        assert abs(abs(w @ axis) - math.pi) < 1e-12
    if ARM.exists():                                  # repo C divides by sin(theta)
        sys.path.insert(0, str(ARM / "arm_ibvs"))
        from arm_ibvs.kinematics import rot_log
        with np.errstate(all="ignore"):
            bad = rot_log(np.diag([-1.0, -1.0, 1.0]))
        assert not np.allclose(np.abs(bad), [0, 0, math.pi])


def test_euler_angles_and_gimbal_lock():
    for _ in range(200):
        rpy = RNG.uniform([-3.1, -1.5, -3.1], [3.1, 1.5, 3.1])
        assert np.allclose(g.rpy_from_matrix(g.matrix_from_rpy(*rpy)), rpy, atol=1e-9)
        b, h, rate = g.rpy_rate_matrix(*rpy), 1e-6, RNG.normal(size=3)
        dr = (g.matrix_from_rpy(*(rpy + h * rate)) - g.matrix_from_rpy(*(rpy - h * rate))) / (2 * h)
        s = dr @ g.matrix_from_rpy(*rpy).T            # R' R^T = hat(w_base)
        assert np.allclose(b @ rate, [s[2, 1], s[0, 2], s[1, 0]], atol=1e-7)
        assert np.linalg.det(b) == pytest.approx(math.cos(rpy[1]))
    lock = g.matrix_from_rpy(0.4, math.pi / 2, 0.1)
    assert np.allclose(lock, g.matrix_from_rpy(0.7, math.pi / 2, 0.4), atol=1e-12)
    assert np.allclose(g.matrix_from_rpy(*g.rpy_from_matrix(lock)), lock, atol=1e-9)


def test_quaternion_algebra_agrees_with_matrices():
    for w1, w2 in zip(random_w(), random_w()):
        a, b, p = g.quat_exp(w1), g.quat_exp(w2), RNG.normal(size=3)
        ra, rb = g.exp_so3(w1), g.exp_so3(w2)
        assert np.allclose(g.matrix_from_quat(g.quat_mul(a, b)), ra @ rb, atol=1e-12)
        assert np.allclose(g.quat_rotate(a, p), ra @ p, atol=1e-12)
        assert np.allclose(g.matrix_from_quat(g.quat_conj(a)), ra.T, atol=1e-12)
        assert np.allclose(g.matrix_from_quat(-a), ra, atol=1e-12)
        q = g.quat_from_matrix(ra)
        assert min(np.linalg.norm(q - a), np.linalg.norm(q + a)) < 1e-12


def test_quaternion_derivative():
    for w in random_w(50):
        q, wb, h = g.quat_exp(w), RNG.normal(size=3), 1e-6
        num = (g.quat_mul(q, g.quat_exp(h * wb)) - g.quat_mul(q, g.quat_exp(-h * wb))) / (2 * h)
        assert np.allclose(num, 0.5 * g.quat_mul(q, np.append(wb, 0)), atol=1e-8)
        ws = g.matrix_from_quat(q) @ wb               # same rate seen from the base frame
        assert np.allclose(num, 0.5 * g.quat_mul(np.append(ws, 0), q), atol=1e-8)


def test_left_and_right_jacobian_and_their_inverse():
    h = 1e-6
    for w in random_w(50):
        rate = RNG.normal(size=3)
        r = g.exp_so3(w)
        r_dot = (g.exp_so3(w + h * rate) - g.exp_so3(w - h * rate)) / (2 * h)
        assert np.allclose(r_dot @ r.T, g.hat(g.left_jacobian(w) @ rate), atol=1e-7)      # fixed frame
        assert np.allclose(r.T @ r_dot, g.hat(g.left_jacobian(-w) @ rate), atol=1e-7)     # body frame: J_r
        assert np.allclose(g.left_jacobian_inv(w) @ g.left_jacobian(w), np.eye(3), atol=1e-9)
        small = 1e-5 * rate                                                               # BCH, first order
        exact = g.log_so3(g.exp_so3(w) @ g.exp_so3(small))
        assert np.linalg.norm(exact - w - g.left_jacobian_inv(-w) @ small) < 1e-7
    assert np.allclose(g.left_jacobian_inv([0, 0, 9e-5]), g.left_jacobian_inv([0, 0, 1.1e-4]), atol=1.1e-5)


def test_adjoint_moves_a_twist():
    for w in random_w(20):
        t, xi = g.exp_se3(np.concatenate([RNG.normal(size=3), w])), 0.3 * RNG.normal(size=6)
        assert np.allclose(t @ g.exp_se3(xi) @ g.inv_se3(t), g.exp_se3(g.adjoint(t) @ xi), atol=1e-10)


def test_euler_drift_has_a_closed_form():
    w, dt, n = 3.0, 0.02, 3000
    x = 0.5 * w * dt
    angle, norm = g.euler_drift([0, 0, w], dt, n, False)
    assert angle == pytest.approx(2 * n * (x - math.atan(x)), rel=1e-6)
    assert norm == pytest.approx((1 + x * x) ** (n / 2), rel=1e-9)


def test_slerp_is_the_geodesic_and_takes_the_short_way():
    for w1, w2 in zip(random_w(), random_w()):
        a, b, s = g.quat_exp(w1), g.quat_exp(w2), RNG.uniform()
        ra, rb = g.exp_so3(w1), g.exp_so3(w2)
        geo = ra @ g.exp_so3(s * g.log_so3(ra.T @ rb))
        assert np.allclose(g.matrix_from_quat(g.slerp(a, b, s)), geo, atol=1e-8)
        assert np.allclose(g.matrix_from_quat(g.slerp(a, -b, s)), geo, atol=1e-8)


# ------------------------------------------------------------------ the real tf2
def stamped(t, parent, child, p, q):
    from geometry_msgs.msg import TransformStamped
    from rclpy.time import Time
    m = TransformStamped()
    m.header.stamp = Time(nanoseconds=round(t * 1e9)).to_msg()
    m.header.frame_id, m.child_frame_id = parent, child
    v, r = m.transform.translation, m.transform.rotation
    v.x, v.y, v.z = map(float, p)
    r.x, r.y, r.z, r.w = map(float, q)
    return m


def real_lookup(core, target, source, t):
    from rclpy.time import Time
    m = core.lookup_transform_core(target, source, Time(nanoseconds=round((t or 0.0) * 1e9))).transform
    p, q = m.translation, m.rotation
    return g.make_t(g.matrix_from_quat([q.x, q.y, q.z, q.w]), [p.x, p.y, p.z])


@ros
def test_tiny_buffer_equals_tf2_buffer_core():
    import tf2_py
    from rclpy.duration import Duration
    core, tiny = tf2_py.BufferCore(Duration(seconds=10.0)), g.TinyBuffer()
    tree = [("map", "odom", 0.5), ("odom", "base", 1 / 30), ("base", "arm", 0.02), ("odom", "other", 0.1)]
    for parent, child, dt in tree:
        for k in range(int(3 / dt) + 1):
            args = 100 + k * dt, RNG.normal(size=3), g.quat_exp(RNG.normal(size=3))
            core.set_transform(stamped(args[0], parent, child, *args[1:]), "test")
            tiny.set(parent, child, *args)
    p, q = [0.1, 0.0, 0.18], g.quat_exp([0, 0, math.pi])
    core.set_transform_static(stamped(0, "base", "laser", p, q), "test")
    tiny.set("base", "laser", 0.0, p, q, static=True)
    frames = ["map", "odom", "base", "arm", "laser", "other"]
    for _ in range(300):
        a, b = RNG.choice(frames, 2, replace=False)
        t = None if RNG.uniform() < 0.2 else RNG.uniform(100.0, 102.9)
        assert np.allclose(real_lookup(core, a, b, t), tiny.lookup(a, b, t), atol=1e-7)


@ros
def test_both_buffers_forget_the_same_samples():
    import tf2_py
    from rclpy.duration import Duration
    core, tiny, refused = tf2_py.BufferCore(Duration(seconds=2.0)), g.TinyBuffer(cache=2.0), 0
    for k in range(150):
        t, p, q = 100 + 0.04 * k, RNG.normal(size=3), g.quat_exp(RNG.normal(size=3))
        core.set_transform(stamped(t, "odom", "base", p, q), "a")
        tiny.set("odom", "base", t, p, q)
        ask = t + RNG.uniform(-3.0, 0.2)
        try:
            truth = real_lookup(core, "odom", "base", ask)
        except tf2_py.ExtrapolationException:
            refused += 1
            with pytest.raises(g.Extrapolation):
                tiny.lookup("odom", "base", ask)
        else:
            assert np.allclose(truth, tiny.lookup("odom", "base", ask), atol=1e-6)
    assert 20 < refused < 130


@ros
def test_tf2_error_messages_quoted_in_the_chapter():
    import tf2_py
    from rclpy.duration import Duration
    core, i = tf2_py.BufferCore(Duration(seconds=10.0)), [0, 0, 0, 1]
    with pytest.raises(tf2_py.LookupException, match="does not exist"):
        real_lookup(core, "odom", "base", 100.0)
    core.set_transform(stamped(100.0, "odom", "base", [0, 0, 0], i), "a")
    with pytest.raises(tf2_py.ExtrapolationException, match="only time 100.000000 is in the buffer"):
        real_lookup(core, "odom", "base", 100.01)
    core.set_transform(stamped(100.1, "odom", "base", [1, 0, 0], i), "a")
    with pytest.raises(tf2_py.ExtrapolationException, match="extrapolation into the future"):
        real_lookup(core, "odom", "base", 100.13)
    with pytest.raises(tf2_py.ExtrapolationException, match="extrapolation into the past"):
        real_lookup(core, "odom", "base", 99.95)
    core.set_transform(stamped(100.0, "cam", "qr", [1, 0, 0], i), "a")
    with pytest.raises(tf2_py.ConnectivityException, match="not part of the same tree"):
        real_lookup(core, "odom", "qr", None)
    for t in (115.0, 115.1):                          # pruning happens on the next insertion
        core.set_transform(stamped(t, "odom", "base", [2, 0, 0], i), "a")
    with pytest.raises(tf2_py.ExtrapolationException, match="into the past"):
        real_lookup(core, "odom", "base", 100.05)     # samples older than 10 s are gone
    core.set_transform(stamped(115.2, "map", "base", [7, 0, 0], i), "b")
    with pytest.raises(tf2_py.ConnectivityException):
        real_lookup(core, "odom", "base", None)       # a second parent silently took the frame over


# ------------------------------------------------------------------ real DDS and executors
@pytest.fixture(scope="module")
def ctx():
    if not rclpy.ok():
        rclpy.init()
    yield
    rclpy.try_shutdown()


def spin(ex, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        ex.spin_once(timeout_sec=0.01)


# --8<-- [start:qos]
def connects(pub, sub):
    """Would rmw match a publisher and a subscription with these QoS fields?"""
    from rclpy.qos import QoSCompatibility, QoSProfile, qos_check_compatible
    level, _reason = qos_check_compatible(QoSProfile(depth=1, **pub), QoSProfile(depth=1, **sub))
    return level != QoSCompatibility.ERROR


def check_matrix():
    from rclpy.duration import Duration
    from rclpy.qos import DurabilityPolicy as D, LivelinessPolicy as L, ReliabilityPolicy as R
    ranked = {"reliability": [R.BEST_EFFORT, R.RELIABLE],
              "durability": [D.VOLATILE, D.TRANSIENT_LOCAL],
              "liveliness": [L.AUTOMATIC, L.MANUAL_BY_TOPIC]}
    for name, order in ranked.items():                       # offered must be at least requested
        for offered, requested in itertools.product(range(2), repeat=2):
            assert connects({name: order[offered]}, {name: order[requested]}) == (offered >= requested)
    fast, slow = Duration(nanoseconds=50 * 10 ** 6), Duration(nanoseconds=100 * 10 ** 6)
    for name in ("deadline", "liveliness_lease_duration"):   # a shorter period is a stronger promise
        assert connects({name: fast}, {name: slow}) and connects({name: slow}, {name: slow})
        assert not connects({name: slow}, {name: fast})
        assert connects({name: slow}, {}) and not connects({}, {name: slow})
    assert connects({"lifespan": fast}, {"lifespan": slow})  # lifespan never blocks a connection
# --8<-- [end:qos]


@ros
def test_qos_compatibility_matrix():
    check_matrix()


@ros
def test_durability_lifespan_and_silent_mismatch_at_run_time(ctx):
    from rclpy.duration import Duration
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy as D, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from std_msgs.msg import String
    n, ex = rclpy.create_node("qos_run"), SingleThreadedExecutor()
    ex.add_node(n)
    cases = {"vv": (D.VOLATILE, D.VOLATILE, {}), "tt": (D.TRANSIENT_LOCAL, D.TRANSIENT_LOCAL, {}),
             "tv": (D.TRANSIENT_LOCAL, D.VOLATILE, {}), "vt": (D.VOLATILE, D.TRANSIENT_LOCAL, {}),
             "expired": (D.TRANSIENT_LOCAL, D.TRANSIENT_LOCAL, {"lifespan": Duration(nanoseconds=3 * 10 ** 8)})}
    pubs, got = [], {}
    for name, (offer, _, extra) in cases.items():
        p = n.create_publisher(String, name, QoSProfile(depth=3, durability=offer, **extra))
        for i in range(5):
            p.publish(String(data=str(i)))
        pubs.append(p)
    spin(ex, 0.6)                                      # the subscriptions join late
    for name, (_, request, _) in cases.items():
        got[name] = []
        n.create_subscription(String, name, lambda m, k=name: got[k].append(m.data),
                              QoSProfile(depth=10, durability=request))
    spin(ex, 1.0)
    assert got == {"vv": [], "tt": ["2", "3", "4"], "tv": [], "vt": [], "expired": []}

    seen = []
    n.create_subscription(String, "s", lambda m: seen.append(m),
                          QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE))
    p = n.create_publisher(String, "s", qos_profile_sensor_data)
    spin(ex, 0.5)
    p.publish(String(data="lost"))
    spin(ex, 0.2)
    assert seen == [] and p.get_subscription_count() == 0
    ex.shutdown()
    n.destroy_node()


# --8<-- [start:deadlock]
def call_inside_callback(threads, client_group, timer_group):
    """A timer callback waits up to 1 s for a service reply. Returns True if the reply arrived."""
    from rclpy.executors import MultiThreadedExecutor
    from std_srvs.srv import Trigger
    node = rclpy.create_node("caller")
    node.create_service(Trigger, "job", lambda req, res: res, callback_group=client_group)
    client = node.create_client(Trigger, "job", callback_group=client_group)
    result = []

    def tick():
        timer.cancel()
        arrived = threading.Event()
        client.call_async(Trigger.Request()).add_done_callback(lambda _: arrived.set())
        result.append(arrived.wait(1.0))               # blocks this executor thread

    timer = node.create_timer(0.05, tick, callback_group=timer_group)
    executor = MultiThreadedExecutor(num_threads=threads)
    executor.add_node(node)
    end = time.monotonic() + 3.0
    while not result and time.monotonic() < end:
        executor.spin_once(timeout_sec=0.05)
    executor.shutdown()
    node.destroy_node()
    return result[0]
# --8<-- [end:deadlock]


@ros
def test_deadlock_table(ctx):
    from rclpy.callback_groups import MutuallyExclusiveCallbackGroup as Exclusive
    from rclpy.callback_groups import ReentrantCallbackGroup as Reentrant
    same, both = Exclusive(), Reentrant()
    assert call_inside_callback(1, Exclusive(), Exclusive()) is False
    assert call_inside_callback(1, both, both) is False
    assert call_inside_callback(4, same, same) is False
    assert call_inside_callback(4, Exclusive(), Exclusive()) is True
    assert call_inside_callback(4, both, both) is True


def blocked_callers(threads, callers):
    """Several timer callbacks block at the same time, every callback in a group of its own."""
    from rclpy.callback_groups import MutuallyExclusiveCallbackGroup as Own
    from rclpy.executors import MultiThreadedExecutor
    from std_srvs.srv import Trigger
    node, results, timers = rclpy.create_node("callers"), [], []
    gate = threading.Barrier(callers)
    node.create_service(Trigger, "job2", lambda req, res: res, callback_group=Own())

    def add(i):
        client = node.create_client(Trigger, "job2", callback_group=Own())

        def tick():
            timers[i].cancel()
            try:
                gate.wait(0.5)                         # make sure that all callers block together
            except threading.BrokenBarrierError:
                pass
            arrived = threading.Event()
            client.call_async(Trigger.Request()).add_done_callback(lambda _: arrived.set())
            results.append(arrived.wait(1.0))
        timers.append(node.create_timer(0.05, tick, callback_group=Own()))

    for i in range(callers):
        add(i)
    executor = MultiThreadedExecutor(num_threads=threads)
    executor.add_node(node)
    end = time.monotonic() + 4.0
    while len(results) < callers and time.monotonic() < end:
        executor.spin_once(timeout_sec=0.05)
    executor.shutdown(timeout_sec=0.2)
    node.destroy_node()
    return results


@ros
def test_one_thread_more_than_the_blocked_callbacks(ctx):
    assert blocked_callers(2, 2) == [False, False]     # own groups do not help: no thread is left
    assert blocked_callers(3, 2) == [True, True]


# --8<-- [start:window]
def polling_windows(tasks, horizon):
    """Single-threaded executor. tasks: (is_timer, cost, arrival times), in executor order.
    Returns for every task a list of (response time, arrival time)."""
    queues, log, t = [list(a) for _, _, a in tasks], [[] for _ in tasks], 0.0
    while t < horizon:
        ready = [i for i, q in enumerate(queues) if q and q[0] <= t]      # the wait set, read once
        if not ready:
            nxt = min((q[0] for q in queues if q), default=horizon)
            t = max(t, nxt)
            continue
        for i in ready:
            is_timer, cost, arrivals = tasks[i]
            arrived, start = queues[i].pop(0), t
            while is_timer and queues[i] and queues[i][0] <= start:
                queues[i].pop(0)                                          # missed periods are dropped
            t += cost
            log[i].append((t - arrived, arrived))
    return log
# --8<-- [end:window]


def test_response_time_bound():
    worst = 0.0
    for _ in range(300):
        n = RNG.integers(2, 6)
        cost = RNG.uniform(0.001, 0.03, n)
        tasks = []
        for i in range(n):
            period = cost.sum() * RNG.uniform(1.1, 4.0)
            due = np.arange(0, 5, period)
            jitter = 0.0 if i == 0 else 0.3 * period                      # task 0 is a timer
            tasks.append((i == 0, cost[i], np.sort(due + jitter * RNG.random(len(due)))))
        for i, done in enumerate(polling_windows(tasks, 6.0)):
            finish = [a + r for r, a in done]
            for k, (r, a) in enumerate(done):
                waiting = sum(f - cost[i] > a for f in finish[:k])        # not yet taken when this one arrived
                bound = (waiting + 1) * cost.sum() + cost[: i + 1].sum()
                assert r <= bound + 1e-9
                worst = max(worst, r / bound)
    assert worst > 0.7                                                    # the bound is not loose


@ros
def test_response_time_on_the_real_executor(ctx):
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import String
    node, delays = rclpy.create_node("response"), []
    node.create_timer(0.20, lambda: time.sleep(0.04))
    node.create_timer(0.27, lambda: time.sleep(0.03))
    node.create_subscription(String, "fast", lambda m: delays.append(time.perf_counter() - float(m.data)), 10)
    source = rclpy.create_node("source")
    pub, ex = source.create_publisher(String, "fast", 10), SingleThreadedExecutor()
    ex.add_node(node)
    spin(ex, 0.5)
    stop = threading.Event()

    def feed():
        while not stop.wait(0.03 + 0.05 * RNG.random()):
            pub.publish(String(data=str(time.perf_counter())))
    thread = threading.Thread(target=feed)
    thread.start()
    spin(ex, 5.0)
    stop.set()
    thread.join()
    assert len(delays) > 50 and 0.02 < max(delays) < 0.140 + 0.03          # bound 140 ms plus overhead
    node.destroy_node()
    source.destroy_node()


def expected_rounds(m, p):
    """Mean number of send rounds until all m packets have arrived; each is lost with probability p."""
    return sum(1 - (1 - p ** k) ** m for k in range(60))


def test_expected_rounds_of_a_reliable_message():
    for m, p in ((3, 0.01), (34, 0.01), (627, 0.01), (34, 0.1)):
        sim = RNG.geometric(1 - p, size=(20000, m)).max(axis=1).mean()
        assert sim == pytest.approx(expected_rounds(m, p), rel=0.02)
    assert expected_rounds(3, 0.01) == pytest.approx(1.030, abs=1e-3)
    assert expected_rounds(34, 0.01) == pytest.approx(1.293, abs=2e-3)
    assert expected_rounds(627, 0.01) == pytest.approx(2.060, abs=2e-3)


@ros
@pytest.mark.parametrize("own_group", [False, True])
def test_await_frees_the_thread_but_not_the_group(ctx, own_group):
    from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
    from rclpy.executors import SingleThreadedExecutor
    from std_srvs.srv import Trigger
    n, ex, done = rclpy.create_node("awaiter"), SingleThreadedExecutor(), []
    n.create_service(Trigger, "job2", lambda req, res: res, callback_group=ReentrantCallbackGroup())
    cli = n.create_client(Trigger, "job2",
                          callback_group=MutuallyExclusiveCallbackGroup() if own_group else None)

    async def tick():
        timer.cancel()
        done.append(await cli.call_async(Trigger.Request()))

    timer = n.create_timer(0.05, tick)
    ex.add_node(n)
    spin(ex, 1.0)
    assert bool(done) == own_group
    ex.shutdown(timeout_sec=0.2)                       # without a timeout it waits for the stuck callback
    n.destroy_node()


def worst_gap(threads, own_group, seconds=2.0):
    """Longest gap (ms) of a 50 Hz timer while another callback blocks for 200 ms twice a second."""
    from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    n, ex, ticks = rclpy.create_node("starve"), MultiThreadedExecutor(num_threads=threads), []
    ex.add_node(n)
    n.create_timer(0.02, lambda: ticks.append(time.perf_counter()))
    n.create_timer(0.5, lambda: time.sleep(0.2),
                   callback_group=MutuallyExclusiveCallbackGroup() if own_group else None)
    spin(ex, seconds)
    ex.shutdown()
    n.destroy_node()
    return 1e3 * max(b - a for a, b in zip(ticks, ticks[1:]))


@ros
def test_starvation(ctx):
    assert worst_gap(1, True) > 190
    assert worst_gap(4, False) > 190                   # more threads, same group: nothing gained
    assert worst_gap(4, True) < 100


@ros
def test_waiting_for_tf_inside_a_callback(ctx):
    import tf2_ros
    from rclpy.duration import Duration
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.time import Time

    def run(threads, latest):
        n, src = rclpy.create_node("listener"), rclpy.create_node("source")
        buf = tf2_ros.Buffer()
        tf2_ros.TransformListener(buf, n)
        cast, stop, out = tf2_ros.TransformBroadcaster(src), threading.Event(), []

        def publish():
            while not stop.is_set():
                now = src.get_clock().now().nanoseconds * 1e-9
                cast.sendTransform(stamped(now, "odom", "base_footprint", [0, 0, 0], [0, 0, 0, 1]))
                time.sleep(1 / 30)

        def tick():
            when = Time() if latest else n.get_clock().now()
            try:
                buf.lookup_transform("odom", "base_footprint", when, timeout=Duration(seconds=0.2))
                out.append(True)
            except tf2_ros.ExtrapolationException:
                out.append(False)

        ex, th = MultiThreadedExecutor(num_threads=threads), threading.Thread(target=publish)
        ex.add_node(n)
        th.start()
        spin(ex, 0.5)
        n.create_timer(0.25, tick)
        spin(ex, 1.6)
        stop.set()
        th.join()
        ex.shutdown()
        n.destroy_node()
        src.destroy_node()
        return sum(out) / len(out)

    assert run(1, latest=False) == 0.0                 # /tf cannot be received while we sleep
    assert run(1, latest=True) == 1.0
    assert run(4, latest=False) > 0.7


@ros
def test_lifecycle_state_machine(ctx):
    from rclpy.lifecycle import Node, TransitionCallbackReturn as Ret

    class Probe(Node):
        def __init__(self, configure, error):
            super().__init__(f"probe_{time.monotonic_ns()}")
            self.configure, self.error = configure, error

        def on_configure(self, state):
            return self.configure

        def on_error(self, state):
            return self.error

        def state(self):
            return self._state_machine.current_state[1]

    n = Probe(Ret.SUCCESS, Ret.SUCCESS)
    with pytest.raises(Exception, match="not registered"):
        n.trigger_activate()
    seen = [n.state()]
    for step in ("configure", "activate", "deactivate", "cleanup", "configure", "shutdown"):
        getattr(n, "trigger_" + step)()
        seen.append(n.state())
    assert seen == ["unconfigured", "inactive", "active", "inactive", "unconfigured", "inactive", "finalized"]
    for configure, error, end in ((Ret.FAILURE, Ret.SUCCESS, "unconfigured"),
                                  (Ret.ERROR, Ret.SUCCESS, "unconfigured"),
                                  (Ret.ERROR, Ret.FAILURE, "finalized")):
        n = Probe(configure, error)
        n.trigger_configure()
        assert n.state() == end


@ros
def test_dds_names_and_ports(ctx):
    from sensor_msgs.msg import LaserScan
    n = rclpy.create_node("names")
    n.create_publisher(LaserScan, "scan", 1)
    time.sleep(0.3)
    assert ("rt/scan", ["sensor_msgs::msg::dds_::LaserScan_"]) in n.get_topic_names_and_types(no_demangle=True)
    if "fastrtps" not in rclpy.utilities.get_rmw_implementation_identifier() or not Path("/proc/net/udp").exists():
        return
    base = 7400 + 250 * int(os.environ["ROS_DOMAIN_ID"])
    used = {int(line.split()[1].split(":")[1], 16) for line in Path("/proc/net/udp").read_text().splitlines()[1:]}
    assert {base, base + 10, base + 11} <= used
    n.destroy_node()
