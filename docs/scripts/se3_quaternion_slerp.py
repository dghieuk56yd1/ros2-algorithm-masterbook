"""SO(3), SE(3), unit quaternions, SLERP and a minimal tf2 buffer (numpy only, no ROS).

Conventions: T_AB maps coordinates p_A = T_AB @ p_B; twists are [v, w] like geometry_msgs/Twist;
quaternions are [x, y, z, w] like geometry_msgs/Quaternion; angles in rad, lengths in m.
"""
import numpy as np


# --8<-- [start:so3]
def hat(w):
    """so(3) vector -> skew-symmetric matrix, hat(w) @ p == cross(w, p)."""
    return np.array([[0.0, -w[2], w[1]], [w[2], 0.0, -w[0]], [-w[1], w[0], 0.0]])


def exp_so3(w):
    """Rodrigues formula: rotation vector (rad) -> rotation matrix."""
    th, k = np.linalg.norm(w), hat(w)
    if th < 1e-6:                                  # Taylor: sin(th)/th and (1-cos(th))/th^2
        return np.eye(3) + k + 0.5 * k @ k
    return np.eye(3) + np.sin(th) / th * k + (1.0 - np.cos(th)) / th ** 2 * k @ k


def log_so3(r):
    """Rotation matrix -> rotation vector with angle in [0, pi]; also valid at pi."""
    q = quat_from_matrix(r)
    if q[3] < 0.0:                                 # shortest of the two equivalent quaternions
        q = -q
    s = np.linalg.norm(q[:3])                      # = sin(th / 2)
    if s < 1e-9:
        return 2.0 * q[:3]
    return 2.0 * np.arctan2(s, q[3]) * q[:3] / s
# --8<-- [end:so3]


# --8<-- [start:se3]
def _v_matrix(w):
    """V(w) = integral of exp(s * hat(w)) ds over [0, 1]."""
    th, k = np.linalg.norm(w), hat(w)
    if th < 1e-6:
        return np.eye(3) + 0.5 * k + k @ k / 6.0
    return np.eye(3) + (1.0 - np.cos(th)) / th ** 2 * k + (th - np.sin(th)) / th ** 3 * k @ k


def make_t(r, p):
    t = np.eye(4)
    t[:3, :3], t[:3, 3] = r, p
    return t


def inv_se3(t):
    r, p = t[:3, :3], t[:3, 3]
    return make_t(r.T, -r.T @ p)


def exp_se3(xi):
    """Twist [v, w] applied for unit time -> 4x4 transform."""
    v, w = np.asarray(xi[:3], float), np.asarray(xi[3:], float)
    return make_t(exp_so3(w), _v_matrix(w) @ v)


def log_se3(t):
    w = log_so3(t[:3, :3])
    return np.concatenate([np.linalg.solve(_v_matrix(w), t[:3, 3]), w])
# --8<-- [end:se3]


# --8<-- [start:jac]
def left_jacobian(w):
    """J_l(theta): omega in the fixed frame = J_l @ d(theta)/dt. The same matrix as V in exp_se3."""
    return _v_matrix(np.asarray(w, float))


def left_jacobian_inv(w):
    w = np.asarray(w, float)
    th, k = np.linalg.norm(w), hat(w)
    c = 1.0 / 12.0 if th < 1e-4 else (1.0 - 0.5 * th / np.tan(0.5 * th)) / th ** 2
    return np.eye(3) - 0.5 * k + c * k @ k


def adjoint(t):
    """Move a twist [v, w] from frame B to frame A, given T_AB."""
    r, p = t[:3, :3], t[:3, 3]
    a = np.zeros((6, 6))
    a[:3, :3] = a[3:, 3:] = r
    a[:3, 3:] = hat(p) @ r
    return a
# --8<-- [end:jac]


# --8<-- [start:euler]
def matrix_from_rpy(roll, pitch, yaw):
    """URDF / REP 103 convention: Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    return exp_so3([0, 0, yaw]) @ exp_so3([0, pitch, 0]) @ exp_so3([roll, 0, 0])


def rpy_from_matrix(r):
    """Inverse of matrix_from_rpy; at gimbal lock roll is set to 0 (only yaw -+ roll is defined)."""
    cp = np.hypot(r[0, 0], r[1, 0])
    pitch = np.arctan2(-r[2, 0], cp)
    if cp < 1e-9:
        return np.array([0.0, pitch, np.arctan2(-r[0, 1], r[1, 1])])
    return np.array([np.arctan2(r[2, 1], r[2, 2]), pitch, np.arctan2(r[1, 0], r[0, 0])])


def rpy_rate_matrix(roll, pitch, yaw):
    """B with w_base = B @ [roll', pitch', yaw']; det(B) = cos(pitch)."""
    cp, sp, cy, sy = np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    return np.array([[cp * cy, -sy, 0.0], [cp * sy, cy, 0.0], [-sp, 0.0, 1.0]])
# --8<-- [end:euler]


# --8<-- [start:quat]
def quat_mul(a, b):
    """Hamilton product a * b, both [x, y, z, w]."""
    av, bv = np.asarray(a[:3], float), np.asarray(b[:3], float)
    return np.append(a[3] * bv + b[3] * av + np.cross(av, bv), a[3] * b[3] - av @ bv)


def quat_conj(q):
    return np.array([-q[0], -q[1], -q[2], q[3]])


def quat_rotate(q, p):
    """Vector part of q * (p, 0) * conj(q), written without the two full products."""
    u = np.asarray(q[:3], float)
    t = 2.0 * np.cross(u, p)
    return p + q[3] * t + np.cross(u, t)


def quat_exp(w):
    """Rotation vector -> unit quaternion."""
    w = np.asarray(w, float)
    half = 0.5 * np.linalg.norm(w)
    return np.append(0.5 * w * np.sinc(half / np.pi), np.cos(half))    # np.sinc(x) = sin(pi x)/(pi x)


def quat_from_matrix(r):
    """Shepperd's method: divide by the largest component, never by a small one."""
    d = np.array([r[0, 0], r[1, 1], r[2, 2], r[0, 0] + r[1, 1] + r[2, 2]])
    i = int(np.argmax(d))
    q = np.empty(4)
    if i == 3:
        q[:] = r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1], 1.0 + d[3]
    else:
        j, k = (i + 1) % 3, (i + 2) % 3
        q[i] = 1.0 + r[i, i] - r[j, j] - r[k, k]
        q[j], q[k] = r[j, i] + r[i, j], r[k, i] + r[i, k]
        q[3] = r[k, j] - r[j, k]
    return q / np.linalg.norm(q)


def matrix_from_quat(q):
    x, y, z, w = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def quat_integrate(q, w_body, dt):
    """Exact solution of q' = q * (w_body, 0) / 2 for constant w_body (rad/s, body frame)."""
    q = quat_mul(q, quat_exp(np.asarray(w_body, float) * dt))
    return q / np.linalg.norm(q)


def slerp(q0, q1, s):
    """Constant-speed rotation from q0 (s=0) to q1 (s=1) along the shorter arc."""
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    c = q0 @ q1
    if c < 0.0:                                    # q and -q are the same rotation
        q1, c = -q1, -c
    if c > 1.0 - 1e-9:                             # nearly equal: sin(half) -> 0, use nlerp
        q = (1.0 - s) * q0 + s * q1
    else:
        half = np.arccos(c)
        q = (np.sin((1.0 - s) * half) * q0 + np.sin(s * half) * q1) / np.sin(half)
    return q / np.linalg.norm(q)
# --8<-- [end:quat]


# --8<-- [start:buffer]
class Extrapolation(Exception):
    pass


class TinyBuffer:
    """What tf2::BufferCore stores and does: per child frame one parent and a list of stamped poses."""

    def __init__(self, cache=10.0):
        self.cache, self.parent, self.data, self.static = cache, {}, {}, set()

    def set(self, parent, child, stamp, p, q, static=False):
        self.parent[child] = parent
        if static:
            self.static.add(child)
            self.data[child] = [(0.0, np.asarray(p, float), np.asarray(q, float))]
            return
        d = self.data.setdefault(child, [])
        if d:
            oldest_kept = d[-1][0] - self.cache
            if stamp < oldest_kept:                # tf2 warns TF_OLD_DATA and drops it
                return
            while d[0][0] < oldest_kept:           # tf2 prunes before it inserts
                d.pop(0)
        d.append((stamp, np.asarray(p, float), np.asarray(q, float)))
        d.sort(key=lambda e: e[0])

    def _edge(self, child, t):
        """T_parent_child at time t: linear in translation, SLERP in rotation, never extrapolated."""
        d = self.data[child]
        if child in self.static:
            return make_t(matrix_from_quat(d[0][2]), d[0][1])
        if t > d[-1][0]:
            raise Extrapolation(f"into the future: requested {t:.3f}, latest {d[-1][0]:.3f} ({child})")
        if t < d[0][0]:
            raise Extrapolation(f"into the past: requested {t:.3f}, earliest {d[0][0]:.3f} ({child})")
        i = max(1, next(k for k, e in enumerate(d) if e[0] >= t)) if len(d) > 1 else 0
        (t0, p0, q0), (t1, p1, q1) = d[max(i - 1, 0)], d[i]
        s = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
        return make_t(matrix_from_quat(slerp(q0, q1, s)), (1.0 - s) * p0 + s * p1)

    def _to_root(self, frame):
        path = [frame]
        while path[-1] in self.parent:
            path.append(self.parent[path[-1]])
        return path

    def lookup(self, target, source, t=None):
        """T_target_source at time t; t=None means the latest time common to all moving edges."""
        up_t, up_s = self._to_root(target), self._to_root(source)
        top = next((f for f in up_s if f in up_t), None)
        if top is None:
            raise LookupError(f"{target} and {source} are not in the same tree")
        edges_t, edges_s = up_t[:up_t.index(top)], up_s[:up_s.index(top)]
        if t is None:
            t = min((self.data[c][-1][0] for c in edges_t + edges_s if c not in self.static), default=0.0)
        top_t, top_s = np.eye(4), np.eye(4)
        for c in edges_t:
            top_t = self._edge(c, t) @ top_t
        for c in edges_s:
            top_s = self._edge(c, t) @ top_s
        return inv_se3(top_t) @ top_s
# --8<-- [end:buffer]


def rot_angle(r):
    return float(np.linalg.norm(log_so3(r)))


def interpolation_error(v, w, dt):
    """Largest distance (m) between tf2's straight chord and the true arc over one sample gap."""
    t0, t1 = np.eye(4), exp_se3([v * dt, 0, 0, 0, 0, w * dt])
    s = np.linspace(0, 1, 201)
    arc = np.array([exp_se3([v * dt * x, 0, 0, 0, 0, w * dt * x])[:3, 3] for x in s])
    lin = np.array([(1 - x) * t0[:3, 3] + x * t1[:3, 3] for x in s])
    return float(np.linalg.norm(arc - lin, axis=1).max())


def euler_drift(w, dt, steps, exact):
    """Integrate a constant body rate; return the angle error (rad) and |q| before normalizing."""
    q = np.array([0.0, 0.0, 0.0, 1.0])
    for _ in range(steps):
        if exact:
            q = quat_integrate(q, w, dt)
        else:
            q = q + 0.5 * dt * quat_mul(q, np.append(w, 0.0))
    norm = float(np.linalg.norm(q))
    truth = quat_exp(np.asarray(w, float) * dt * steps)
    rel = quat_mul(quat_conj(truth), q / norm)
    return float(2 * np.arctan2(np.linalg.norm(rel[:3]), abs(rel[3]))), norm


def main():
    np.set_printoptions(precision=4, suppress=True)
    deg = np.degrees

    print("== Rodrigues: 90 deg about z, then a general axis")
    w = np.array([0.0, 0.0, np.pi / 2])
    print(exp_so3(w))
    w = np.array([0.3, -0.2, 0.6])
    r = exp_so3(w)
    print("theta =", round(np.linalg.norm(w), 6), " R =\n", r, "\nlog(R) =", log_so3(r))

    print("== RPY order and gimbal lock")
    print("Rx(90) Rz(90) vs Rz(90) Rx(90):\n", exp_so3([np.pi / 2, 0, 0]) @ exp_so3([0, 0, np.pi / 2]),
          "\n", matrix_from_rpy(np.pi / 2, 0, np.pi / 2))
    a, b = matrix_from_rpy(0.4, np.pi / 2, 0.1), matrix_from_rpy(0.7, np.pi / 2, 0.4)
    print("rpy (0.4, 90 deg, 0.1) and (0.7, 90 deg, 0.4) differ by", f"{np.abs(a - b).max():.1e}")
    for p in (0, 60, 85, 89, 89.9):
        b_mat = rpy_rate_matrix(0.0, np.radians(p), 0.0)
        rate = np.linalg.solve(b_mat, [1.0, 0.0, 0.0])
        print(f"pitch {p:5.1f} deg: det = {np.linalg.det(b_mat):.5f}, "
              f"rpy rates for w_x = 1 rad/s: {np.round(rate, 3)}")

    print("== SE(3): exp of a twist, V matrix, log")
    xi = np.array([0.4, 0.0, 0.1, 0.0, 0.0, 3.0]) * 0.5       # v = 0.4 m/s, climb 0.1 m/s, 3 rad/s, 0.5 s
    t = exp_se3(xi)
    print("T =\n", t, "\nlog =", log_se3(t))

    print("== Adjoint and left Jacobian")
    t_lb = inv_se3(make_t(np.eye(3), [0.1, 0.0, 0.18]))            # LiDAR 0.1 m ahead of base_link
    print("base twist (0.4 m/s, 3 rad/s) seen at the LiDAR:", adjoint(t_lb) @ [0.4, 0, 0, 0, 0, 3.0])
    th, rate = np.array([0.0, 0.0, np.pi / 2]), np.array([1.0, 0.0, 0.0])
    print("theta = (0,0,pi/2), theta_dot = (1,0,0) -> omega =", left_jacobian(th) @ rate,
          " |omega| =", round(float(np.linalg.norm(left_jacobian(th) @ rate)), 4))
    print("theta_dot for omega = (1,0,0):", left_jacobian_inv(th) @ rate)

    print("== Quaternions")
    qa, qb = quat_exp([0, 0, np.pi / 2]), quat_exp([np.pi / 2, 0, 0])
    print("qz90 =", qa, " qx90 =", qb, " qz*qx =", quat_mul(qa, qb), " qx*qz =", quat_mul(qb, qa))
    print("rotate x by qz90:", quat_rotate(qa, np.array([1.0, 0, 0])))
    q0, q1 = quat_exp([0, 0, np.radians(170)]), quat_exp([0, 0, np.radians(-170)])
    print("170 -> -170 deg: dot =", round(float(q0 @ q1), 6),
          " slerp(0.5) =", slerp(q0, q1, 0.5), " yaw =", round(deg(2 * np.arctan2(*slerp(q0, q1, 0.5)[2:])), 3))
    q0, q1 = np.array([0, 0, 0, 1.0]), quat_exp([0, 0, np.radians(120)])
    for s in (0.25, 0.5, 0.75):
        n = (1 - s) * q0 + s * q1
        print(f"s={s}: slerp {deg(2 * np.arctan2(*slerp(q0, q1, s)[2:])):.3f} deg, "
              f"nlerp {deg(2 * np.arctan2(*(n / np.linalg.norm(n))[2:])):.3f} deg, "
              f"averaging the matrices gives det = {np.linalg.det((1 - s) * np.eye(3) + s * matrix_from_quat(q1)):.3f}")
    print("== q' integration, w = 3 rad/s for 60 s at 50 Hz")
    for exact in (False, True):
        e, n = euler_drift([0.0, 0.0, 3.0], 0.02, 3000, exact)
        print("exact " if exact else "Euler ", f"angle error {deg(e):.4g} deg, |q| = {n:.6g}")
    x = 0.5 * 3.0 * 0.02
    print(f"closed form: angle error {deg(2 * 3000 * (x - np.arctan(x))):.4g} deg, |q| = {(1 + x * x) ** 1500:.6g}")

    print("== tf2 interpolation against the true arc, v = 0.4 m/s, w = 3 rad/s")
    for dt in (1 / 30, 0.1, 0.5, 1.0):
        print(f"gap {dt * 1000:6.1f} ms: max error {interpolation_error(0.4, 3.0, dt) * 1000:.3f} mm")

    print("== Tiny tf2 buffer")
    b = TinyBuffer()
    yaw = lambda a: quat_exp([0, 0, a])                        # noqa: E731
    b.set("odom", "base_footprint", 100.0, [0, 0, 0], yaw(0.0))
    b.set("odom", "base_footprint", 100.1, [0.04, 0, 0], yaw(0.3))
    b.set("base_footprint", "laser_frame", 0.0, [0.1, 0, 0.18], yaw(0.0), static=True)
    b.set("map", "odom", 100.0, [5.0, 0, 0], yaw(0.0))
    b.set("map", "odom", 100.06, [5.06, 0, 0], yaw(0.0))
    print("odom <- laser at 100.05:\n", b.lookup("odom", "laser_frame", 100.05))
    print("map <- base, latest common time (100.06):\n", b.lookup("map", "base_footprint"))
    for t in (100.13, 99.95):
        try:
            b.lookup("odom", "base_footprint", t)
        except Extrapolation as e:
            print("Extrapolation", e)


if __name__ == "__main__":
    main()
