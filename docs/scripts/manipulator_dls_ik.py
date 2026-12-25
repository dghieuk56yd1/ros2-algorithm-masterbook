"""Arm kinematics and dynamics: DH, PoE, Jacobians, SVD, IK (analytic, transpose, DLS, LM, CLIK,
null space) and RNEA. The example arm is the 5-joint arm of repo C; numpy only, no ROS.

Units: m, rad, kg, N, N.m. Twists are [v, w]; everything is expressed in base_link.
"""
import numpy as np
from se3_quaternion_slerp import exp_se3, exp_so3, hat, make_t, rpy_from_matrix, rpy_rate_matrix

# --8<-- [start:arm]
# arm.urdf.xacro of repo C: joint origin in the parent frame, axis, lower and upper limit
X, Y, Z = np.eye(3)
JOINTS = [(0.060 * Z, Z, -1.449, 1.518),      # joint1 base yaw
          (0.0325 * Z, Y, -1.620, 1.220),     # joint2 shoulder
          (0.120 * Z, Y, -0.550, 1.550),      # joint3 elbow
          (0.040 * Z, Z, -1.396, 1.571),      # joint4 wrist roll
          (0.090 * Z, Y, -0.611, 1.571)]      # joint5 wrist pitch
TOOL = 0.100 * Z
AXES = np.array([j[1] for j in JOINTS])
LOWER, UPPER = np.array([j[2] for j in JOINTS]), np.array([j[3] for j in JOINTS])
SEARCH = np.array([0.0, 0.0, 1.38, 0.0, 1.45])   # search_pose of repo C
H, L1, L2, L3 = 0.0925, 0.120, 0.130, 0.100      # shoulder height, upper arm, forearm, wrist to tip


def frames(q):
    """Pose of every joint frame (after its own rotation) and of the tool, in base_link."""
    out, t = [], np.eye(4)
    for (origin, axis, _, _), qi in zip(JOINTS, q):
        t = t @ make_t(exp_so3(axis * qi), origin)
        out.append(t)
    return out, t @ make_t(np.eye(3), TOOL)


def tip(q):
    return frames(q)[1][:3, 3]
# --8<-- [end:arm]


# --8<-- [start:poe]
POINTS = np.cumsum([j[0] for j in JOINTS], axis=0)          # a point on each axis, zero pose
SCREWS = np.hstack([np.cross(POINTS, AXES), AXES])          # [v, w] with v = -w x p = p x w
M_ZERO = make_t(np.eye(3), POINTS[-1] + TOOL)


def fk_poe(q):
    t = np.eye(4)
    for s, qi in zip(SCREWS, q):
        t = t @ exp_se3(s * qi)
    return t @ M_ZERO
# --8<-- [end:poe]


# --8<-- [start:dh]
# standard DH, A = Rz(theta) Tz(d) Tx(a) Rx(alpha): a, alpha, d, theta offset
DH = np.array([[0.0, -np.pi / 2, H, 0.0],
               [L1, 0.0, 0.0, -np.pi / 2],
               [0.0, np.pi / 2, 0.0, np.pi / 2],
               [0.0, -np.pi / 2, L2, 0.0],
               [L3, 0.0, 0.0, -np.pi / 2]])
R_5_TOOL = np.array([[0.0, 0, 1], [1, 0, 0], [0, 1, 0]])    # DH frame 5 -> tool0 (z = approach)


def fk_dh(q):
    t = np.eye(4)
    for (a, alpha, d, off), qi in zip(DH, q):
        t = t @ make_t(exp_so3(Z * (qi + off)), d * Z) @ make_t(exp_so3(X * alpha), a * X)
    return t @ make_t(R_5_TOOL, np.zeros(3))
# --8<-- [end:dh]


# --8<-- [start:jacobian]
def jacobian(q):
    """6x5 geometric Jacobian [v; w] of the tool origin: column i = [z_i x (p - p_i); z_i]."""
    fr, tool = frames(q)
    cols = []
    for (_, axis, _, _), t in zip(JOINTS, fr):
        z = t[:3, :3] @ axis
        cols.append(np.concatenate([np.cross(z, tool[:3, 3] - t[:3, 3]), z]))
    return np.array(cols).T


def analytic_jacobian(q):
    """6x5 Jacobian of [x, y, z, roll, pitch, yaw]; undefined at pitch = +-90 deg."""
    j = jacobian(q)
    b = rpy_rate_matrix(*rpy_from_matrix(frames(q)[1][:3, :3]))
    return np.vstack([j[:3], np.linalg.solve(b, j[3:])])


def manipulability(j):
    """Yoshikawa's w = sqrt(det(J J^T)) = product of the singular values."""
    return float(np.prod(np.linalg.svd(j, compute_uv=False)))
# --8<-- [end:jacobian]


# --8<-- [start:analytic]
def ik_analytic(p, phi, elbow=1):
    """Joints (q4 = 0) that put the tool at p with the approach axis tilted phi from +z.

    phi = pi points straight down. elbow = +1 / -1 picks the sign of q3. None = out of reach.
    """
    q1 = np.arctan2(p[1], p[0])
    wr = np.hypot(p[0], p[1]) - L3 * np.sin(phi)            # wrist point in the arm plane
    wz = p[2] - H - L3 * np.cos(phi)
    c3 = (wr ** 2 + wz ** 2 - L1 ** 2 - L2 ** 2) / (2 * L1 * L2)
    if abs(c3) > 1.0:
        return None
    q3 = elbow * np.arccos(c3)
    q2 = np.arctan2(wr, wz) - np.arctan2(L2 * np.sin(q3), L1 + L2 * c3)
    return np.array([q1, q2, q3, 0.0, phi - q2 - q3])


def limit_margin(q):
    """Distance (rad) of the worst active joint to its nearest limit; negative = outside."""
    return float(np.minimum(q - LOWER, UPPER - q)[[0, 1, 2, 4]].min())


def best_analytic(p):
    """Scan phi and both elbows, keep the solution farthest from the joint limits."""
    all_q = [ik_analytic(p, phi, e) for phi in np.radians(np.arange(0.0, 181.0)) for e in (1, -1)]
    all_q = [q for q in all_q if q is not None]
    return max(all_q, key=limit_margin) if all_q else None
# --8<-- [end:analytic]


# --8<-- [start:dls]
ACTIVE = [0, 1, 2, 4]                                       # joint4 locked, like locked_joints in repo C


def dls_inverse(j, lam):
    """J^T (J J^T + lam^2 I)^-1; lam = 0 gives the pseudo-inverse."""
    if lam == 0.0:
        return np.linalg.pinv(j)
    return j.T @ np.linalg.inv(j @ j.T + lam ** 2 * np.eye(len(j)))


def adaptive_lambda(j, sigma_0=0.04, lam_max=0.04):
    """Damping only close to a singularity (sigma_min < sigma_0), zero elsewhere."""
    s = np.linalg.svd(j, compute_uv=False)[-1]
    return 0.0 if s >= sigma_0 else lam_max * np.sqrt(1.0 - (s / sigma_0) ** 2)


def dls_velocity(q, v, lam, push):
    """Joint rates for tool velocity v (m/s) with joint limits and a null-space rate `push`.

    A joint that sits at a limit and wants to leave is removed and the rest is solved again.
    """
    free = np.array([i in ACTIVE for i in range(5)])
    while True:
        j = jacobian(q)[:3] * free
        ji = dls_inverse(j, adaptive_lambda(j) if lam is None else lam)
        qd = ji @ v + (np.diag(free.astype(float)) - ji @ j) @ (push * free)
        stuck = free & (((q >= UPPER) & (qd > 0)) | ((q <= LOWER) & (qd < 0)))
        if not stuck.any():
            return qd
        free = free & ~stuck
        if not free.any():
            return np.zeros(5)


def centering(q, gain):
    """Null-space rate that pushes every joint towards the middle of its range."""
    return -gain * (q - 0.5 * (LOWER + UPPER)) / (UPPER - LOWER) ** 2
# --8<-- [end:dls]


# --8<-- [start:solvers]
def ik_numeric(target, q0, method="dls", lam=0.02, tol=1e-3, max_iter=200):
    """Position IK with joints ACTIVE. Returns (q, iterations, final error in m)."""
    q, mu = np.array(q0, float), 1e-3
    for k in range(max_iter + 1):
        e = target - tip(q)
        if np.linalg.norm(e) < tol or k == max_iter:
            return q, k, float(np.linalg.norm(e))
        j = jacobian(q)[:3][:, ACTIVE]
        if method == "transpose":
            f = j @ j.T @ e
            dq = (e @ f) / max(f @ f, 1e-12) * j.T @ e        # best step along J^T e
        elif method == "pinv":
            dq = np.linalg.pinv(j) @ e
        elif method == "dls":
            dq = dls_inverse(j, lam) @ e
        else:                                                 # Levenberg-Marquardt: adapt mu = lam^2
            dq = dls_inverse(j, np.sqrt(mu)) @ e
        trial = q.copy()
        trial[ACTIVE] += np.clip(dq, -0.3, 0.3)
        trial = np.clip(trial, LOWER, UPPER)
        if method == "lm":
            better = np.linalg.norm(target - tip(trial)) < np.linalg.norm(e)
            mu = max(mu * 0.3, 1e-8) if better else min(mu * 4.0, 1.0)
            if not better:
                continue
        q = trial
# --8<-- [end:solvers]


# --8<-- [start:clik]
def follow(path, q0, duration, lam, gain, dt=0.02, push_gain=0.0, qd_max=np.inf, stretch=False):
    """CLIK along path(s), s in [0, 1]: qd = J#(xd' + K e). Returns joints, rates, errors, time.

    Above qd_max either every joint is clipped alone, or (stretch) time itself is slowed down.
    """
    q, s, ds = np.array(q0, float), 0.0, dt / duration
    qs, qds, errs = [q], [], []
    while s < 1.0 - 1e-9:
        x = path(s)
        errs.append(float(np.linalg.norm(x - tip(q))))
        v = (path(min(s + ds, 1.0)) - x) / dt
        qd = dls_velocity(q, v + gain * (x - tip(q)), lam, centering(q, push_gain))
        slow = min(1.0, qd_max / max(np.abs(qd).max(), 1e-9)) if stretch else 1.0
        qd = np.clip(slow * qd, -qd_max, qd_max)
        q, s = np.clip(q + qd * dt, LOWER, UPPER), min(s + slow * ds, 1.0)
        qs.append(q)
        qds.append(qd)
    errs.append(float(np.linalg.norm(path(1.0) - tip(q))))
    return np.array(qs), np.array(qds), np.array(errs), dt * len(qds)
# --8<-- [end:clik]


# --8<-- [start:rnea]
def rnea(chain, q, qd, qdd, gravity=(0.0, 0.0, -9.81)):
    """Joint torques of a revolute chain. Each link: (origin, axis, mass, com, inertia at com)."""
    w = al = np.zeros(3)
    a = -np.asarray(gravity, float)                         # accelerate the base up instead of gravity
    fwd = []
    for (origin, axis, m, c, inertia), qi, di, ddi in zip(chain, q, qd, qdd):
        r = exp_so3(axis * qi)                              # parent <- link
        a = r.T @ (a + np.cross(al, origin) + np.cross(w, np.cross(w, origin)))
        w_in = r.T @ w
        w = w_in + axis * di
        al = r.T @ al + np.cross(w_in, axis * di) + axis * ddi
        ac = a + np.cross(al, c) + np.cross(w, np.cross(w, c))
        fwd.append((r, m * ac, inertia @ al + np.cross(w, inertia @ w)))
    f = n = np.zeros(3)
    tau = np.zeros(len(chain))
    r_next, p_next = np.eye(3), np.zeros(3)
    for i in reversed(range(len(chain))):
        origin, axis, _, c, _ = chain[i]
        r, force, moment = fwd[i]
        f_child = r_next @ f
        n = moment + np.cross(c, force) + r_next @ n + np.cross(p_next, f_child)
        f = force + f_child
        tau[i] = axis @ n
        r_next, p_next = r, origin
    return tau


def mass_matrix(chain, q):
    """Column j of M(q) is the torque for unit acceleration of joint j, no speed, no gravity."""
    z, n = np.zeros(len(chain)), len(chain)
    return np.array([rnea(chain, q, z, np.eye(n)[j], (0, 0, 0)) for j in range(n)]).T
# --8<-- [end:rnea]


# --8<-- [start:planar]
def planar_2r(q, qd, l1, c1, c2, m1, m2, i1, i2, g=9.81):
    """M, C, g of a 2R arm in a vertical plane; q1 from the horizontal, q2 relative to link 1."""
    k, h = m2 * l1 * c2 * np.cos(q[1]), m2 * l1 * c2 * np.sin(q[1])
    m = np.array([[i1 + i2 + m1 * c1 ** 2 + m2 * (l1 ** 2 + c2 ** 2) + 2 * k, i2 + m2 * c2 ** 2 + k],
                  [i2 + m2 * c2 ** 2 + k, i2 + m2 * c2 ** 2]])
    c = np.array([[-h * qd[1], -h * (qd[0] + qd[1])], [h * qd[0], 0.0]])
    g2 = m2 * c2 * g * np.cos(q[0] + q[1])
    return m, c, np.array([(m1 * c1 + m2 * l1) * g * np.cos(q[0]) + g2, g2])
# --8<-- [end:planar]


# --8<-- [start:regressor]
def regressor_2r(q, qd, qdd, g=9.81):
    """tau = Y(q, qd, qdd) @ pi for the 2R arm: every unknown mass property sits in pi."""
    c, s = np.cos(q[1]), np.sin(q[1])
    g1, g12 = g * np.cos(q[0]), g * np.cos(q[0] + q[1])
    return np.array([[qdd[0], qdd[0] + qdd[1],
                      c * (2 * qdd[0] + qdd[1]) - s * (2 * qd[0] * qd[1] + qd[1] ** 2), g1, g12],
                     [0.0, qdd[0] + qdd[1], c * qdd[0] + s * qd[0] ** 2, 0.0, g12]])


def parameters_2r(l1, c1, c2, m1, m2, i1, i2):
    return np.array([i1 + m1 * c1 ** 2 + m2 * l1 ** 2, i2 + m2 * c2 ** 2, m2 * l1 * c2,
                     m1 * c1 + m2 * l1, m2 * c2])
# --8<-- [end:regressor]


TWO_R = dict(l1=0.120, c1=0.060, c2=0.090, m1=0.095, m2=0.170, i1=1.2e-4, i2=5.0e-4)


def two_r_chain(p=TWO_R):
    return [(np.zeros(3), -Y, p["m1"], p["c1"] * X, p["i1"] * np.eye(3)),
            (p["l1"] * X, -Y, p["m2"], p["c2"] * X, p["i2"] * np.eye(3))]


# masses and centres of the URDF of repo C (finger_link is added to link5); inertias there are 1e-4
_M5, _MF = 0.0534, 0.020
ARM_LINKS = [(0.095, 0.01625 * Z), (0.095, 0.060 * Z), (0.0334, 0.020 * Z), (0.0434, 0.045 * Z),
             (_M5 + _MF, (_M5 * 0.020 * Z + _MF * (0.040 * Z + 0.015 * Y)) / (_M5 + _MF))]


def arm_chain(payload=0.0):
    out = [(j[0], j[1], m, c, 1e-4 * np.eye(3)) for j, (m, c) in zip(JOINTS, ARM_LINKS)]
    if payload:                                             # point mass at the tool
        o, a, m, c, _ = out[-1]
        mt = m + payload
        ct = (m * c + payload * TOOL) / mt
        inertia = 1e-4 * np.eye(3)
        for mass, p in ((m, c), (payload, TOOL)):
            inertia = inertia - mass * hat(p - ct) @ hat(p - ct)
        out[-1] = (o, a, mt, ct, inertia)
    return out


# --8<-- [start:bases]
def wheel_row(x, y, beta, gamma, r):
    """Row a with wheel rate = a @ [vx, vy, omega]. Wheel at (x, y), rolling direction beta,
    roller axis turned by gamma from the rolling direction (0 = plain or omni wheel, +-45 deg = Mecanum)."""
    ax, ay = np.cos(beta + gamma), np.sin(beta + gamma)              # only this direction must not slip
    return np.array([ax, ay, x * ay - y * ax]) / (r * np.cos(gamma))


def skid_steer_twist(wl, wr, r, track, chi):
    """Body twist (v, omega) of a skid-steer base; chi = |y_ICR| spacing / track >= 1."""
    return r * (wr + wl) / 2, r * (wr - wl) / (chi * track)


def mecanum_inverse(r, lx, ly):
    """Wheel rates [fl, fr, rl, rr] = A @ [vx, vy, omega] for 45 deg rollers in an X layout."""
    k = lx + ly
    return np.array([[1, -1, -k], [1, 1, k], [1, 1, -k], [1, -1, k]]) / r


def ackermann_angles(kappa, wheelbase, track):
    """Left and right steering angle (rad) for path curvature kappa (1/m, left positive)."""
    return (np.arctan2(wheelbase * kappa, 1 - kappa * track / 2),
            np.arctan2(wheelbase * kappa, 1 + kappa * track / 2))
# --8<-- [end:bases]


# --8<-- [start:skid]
def slip_factor(wheelbase, track, mu_ratio=1.0):
    """chi of a 4-wheel skid-steer base with equal wheel loads; mu_ratio = lateral / longitudinal grip."""
    return 1.0 + (mu_ratio * wheelbase / track) ** 2


def skid_steer_equilibrium(rates, wheels, loads, r, mu=(1.0, 1.0), iterations=2000):
    """Body twist [vx, vy, omega] at which the friction forces of all wheels cancel (steady motion).

    That twist minimises the friction power sum N |mu * slip|, a convex function: reweighted
    least squares. wheels: (x, y) of every contact, rates: wheel speeds (rad/s), loads: N.
    """
    a = np.array([row for x, y in wheels for row in ([mu[0], 0, -mu[0] * y], [0, mu[1], mu[1] * x])])
    b = np.array([v for w in rates for v in (mu[0] * r * w, 0.0)])
    xi = np.linalg.lstsq(a, b, rcond=None)[0]
    for _ in range(iterations):
        slip = np.linalg.norm((a @ xi - b).reshape(-1, 2), axis=1)
        weight = np.repeat(np.sqrt(np.asarray(loads) / np.maximum(slip, 1e-9)), 2)
        new = np.linalg.lstsq(a * weight[:, None], b * weight, rcond=None)[0]
        if np.linalg.norm(new - xi) < 1e-13:
            break
        xi = new
    return xi
# --8<-- [end:skid]


def show_kinematics():
    print("== FK three ways at the search pose of repo C")
    for name, t in (("frames", frames(SEARCH)[1]), ("PoE", fk_poe(SEARCH)), ("DH", fk_dh(SEARCH))):
        print(f"{name:7s} p = {t[:3, 3]}  approach = {t[:3, 2]}")
    print("screws [v, w]:\n", SCREWS)
    j = jacobian(SEARCH)
    print("J at search:\n", j)
    print("2 deg shoulder sag: tip moves", 1000 * j[:3, 1] * np.radians(2), "mm at radius",
          round(float(np.hypot(*frames(SEARCH)[1][:2, 3])), 4))

    print("== Singular values of the position Jacobian (joints 1, 2, 3, 5)")
    poses = {"search": SEARCH, "straight up": np.zeros(5), "stretched forward": np.array([0, np.pi / 2, 0, 0, 0]),
             "grasp x=0.22": ik_analytic(np.array([0.22, 0, 0.03]), np.radians(170)),
             "20 mm from J1 axis": best_analytic(np.array([0.02, 0, 0.30]))}
    for name, q in poses.items():
        jp = jacobian(q)[:3][:, ACTIVE]
        u, s, _ = np.linalg.svd(jp)
        cond = s[0] / s[-1] if s[-1] > 1e-12 else np.inf
        print(f"{name:18s} sigma = {s}  w = {manipulability(jp):.2e}  cond = {cond:.1f}  weak direction = {u[:, -1]}")


def show_ik():
    print("== Analytic IK: p = (0.20, 0.05, 0.05), approach 160 deg from +z")
    p = np.array([0.20, 0.05, 0.05])
    for elbow in (1, -1):
        q = ik_analytic(p, np.radians(160), elbow)
        ok = bool(np.all(q >= LOWER) and np.all(q <= UPPER))
        print(f"elbow {elbow:+d}: q = {q} rad, inside limits: {ok}, "
              f"FK error = {np.linalg.norm(tip(q) - p):.1e} m")

    print("== Numeric IK, 150 reachable targets, start at the search pose, tol 1 mm, max 200 iterations")
    rng = np.random.default_rng(0)
    goals = []
    for q in rng.uniform(LOWER, UPPER, (150, 5)):
        q[3] = 0.0
        goals.append(tip(q))
    for method, lam in (("transpose", 0), ("pinv", 0), ("dls", 0.02), ("dls", 0.1), ("lm", 0)):
        res = [ik_numeric(p, SEARCH, method, lam) for p in goals]
        its = [k for _, k, e in res if e < 1e-3]
        print(f"{method:9s} lam={lam:<5} solved {100 * len(its) / len(goals):5.1f} %, "
              f"median {np.median(its):4.0f}, 95 % {np.percentile(its, 95):4.0f} iterations")
    left = [p for p, r in zip(goals, res) if r[2] >= 1e-3]
    tries = 0
    while left and tries < 10:
        tries += 1
        start = rng.uniform(LOWER, UPPER) * [1, 1, 1, 0, 1]
        left = [p for p in left if ik_numeric(p, start, "lm")[2] >= 1e-3]
    print(f"lm with restarts from random poses: {len(left)} targets left after {tries} restarts")

    print("== Target 5 cm out of reach: does the joint motion settle?")
    far = np.array([0.40 * np.sin(0.9), 0.0, H + 0.40 * np.cos(0.9)])
    for method, lam in (("pinv", 0), ("dls", 0.02), ("dls", 0.1), ("lm", 0)):
        q100, _, e = ik_numeric(far, SEARCH, method, lam, max_iter=100)
        q101, _, _ = ik_numeric(far, SEARCH, method, lam, max_iter=101)
        print(f"{method:5s} lam={lam:<5} error {1000 * e:7.2f} mm (best possible 50.00), "
              f"step 100->101: {np.degrees(np.abs(q101 - q100).max()):.4f} deg")


def cross_path(s):
    """Sideways line that passes 20 mm from the joint1 axis at height 0.30 m."""
    return np.array([0.020, -0.10 + 0.20 * s, 0.30])


def show_singularity():
    print("== Joint rate needed for 0.1 m/s sideways at distance rho from the joint1 axis")
    v = np.array([0.0, 0.1, 0.0])
    for rho in (0.100, 0.050, 0.020, 0.010, 0.001):
        q = best_analytic(np.array([rho, 0.0, 0.30]))
        j = jacobian(q)[:3] * np.array([1, 1, 1, 0, 1])
        row = [np.abs(dls_inverse(j, lam) @ v).max() for lam in (0.0, 0.02, 0.05)]
        s = np.linalg.svd(j, compute_uv=False)[-1]
        print(f"rho = {1000 * rho:5.1f} mm: sigma_min = {s:.4f}, pinv {row[0]:7.2f}, "
              f"DLS 0.02 {row[1]:5.2f}, DLS 0.05 {row[2]:5.2f} rad/s")

    print("== 20 cm sideways in 2 s, passing 20 mm from the joint1 axis")
    q0 = best_analytic(cross_path(0.0))
    for name, lam, cap, stretch in (("pinv, no limit", 0.0, np.inf, False), ("pinv, clip 1.5", 0.0, 1.5, False),
                                    ("DLS 0.02, clip 1.5", 0.02, 1.5, False),
                                    ("DLS adaptive, clip", None, 1.5, False),
                                    ("pinv, slow down", 0.0, 1.5, True), ("DLS 0.02, slow down", 0.02, 1.5, True)):
        _, qd, e, t = follow(cross_path, q0, 2.0, lam, 5.0, qd_max=cap, stretch=stretch)
        print(f"{name:20s} max |qd| = {np.abs(qd).max():5.2f} rad/s, max error = {1000 * e.max():6.2f} mm, "
              f"end error = {1000 * e[-1]:5.2f} mm, time = {t:.2f} s")

    print("== CLIK against drift: 5 laps of a 4 cm circle in 25 s, dt = 20 ms")

    def circle(s):
        return np.array([0.22 + 0.04 * np.cos(10 * np.pi * s), 0.04 * np.sin(10 * np.pi * s), 0.10])

    q0 = best_analytic(circle(0.0))
    for gain in (0.0, 2.0, 5.0, 20.0, 110.0):
        _, _, e, _ = follow(circle, q0, 25.0, 0.0, gain)
        print(f"K = {gain:5.1f} 1/s: error after 5 laps {1000 * e[-1]:9.4f} mm, max {1000 * e.max():9.4f} mm")

    print("== Null space: tool held still, joints pushed to the middle of their range")
    p = np.array([0.20, 0.0, 0.10])
    q0 = min((ik_analytic(p, a) for a in np.radians(np.arange(90.0, 180.0))),
             key=lambda q: abs(limit_margin(q) - np.radians(1.0)))
    for push in (0.0, 4.0):
        qs, _, e, _ = follow(lambda s: p, q0, 5.0, 0.0, 5.0, push_gain=push)
        print(f"push {push}: margin {np.degrees(limit_margin(qs[0])):.2f} -> {np.degrees(limit_margin(qs[-1])):.2f} deg, "
              f"q {np.degrees(qs[0])[ACTIVE]} -> {np.degrees(qs[-1])[ACTIVE]} deg, tool moved at most {1000 * e.max():.3f} mm")


def show_dynamics():
    print("== 2R arm: closed form against RNEA")
    q, qd, qdd = np.radians([30.0, 45.0]), np.array([1.0, -0.5]), np.array([2.0, 1.0])
    m, c, g = planar_2r(q, qd, **TWO_R)
    np.set_printoptions(precision=6, suppress=True)
    print("M =\n", m, "\nC =\n", c, "\ng =", g)
    print("M qdd =", m @ qdd, " C qd =", c @ qd, " tau =", m @ qdd + c @ qd + g)
    print("RNEA tau =", rnea(two_r_chain(), q, qd, qdd))
    np.set_printoptions(precision=4, suppress=True)
    print("== Gravity torque of repo C's arm (URDF masses), stretched forward")
    out = np.array([0.0, np.pi / 2, 0, 0, 0])
    zero = np.zeros(5)
    for load in (0.0, 0.05, 0.1, 0.2):
        print(f"payload {load:.2f} kg: tau = {rnea(arm_chain(load), out, zero, zero)} N.m")
    t0 = rnea(arm_chain(), out, zero, zero)
    print("payload that brings joint2 to 0.9 N.m:", round((0.9 - abs(t0[1])) / (9.81 * (L1 + L2 + L3)), 3), "kg")
    grasp = ik_analytic(np.array([0.22, 0, 0.03]), np.radians(170))
    print("at the grasp pose:", rnea(arm_chain(), grasp, zero, zero))
    print("diag M stretched:", np.diag(mass_matrix(arm_chain(), out)))
    np.set_printoptions(precision=5, suppress=True)
    print("== Mass parameters of the 2R arm from 200 torque samples, 3 mN.m noise")
    print("true  ", parameters_2r(**TWO_R))
    for moving in (True, False):
        est, rank = identify_2r(moving=moving)
        print("moving" if moving else "static", est, " rank", rank)
    np.set_printoptions(precision=4, suppress=True)


def identify_2r(noise=0.003, n=200, moving=True, seed=0):
    """Least-squares estimate of parameters_2r from noisy torque samples; returns (estimate, rank)."""
    rng = np.random.default_rng(seed)
    rows, tau = [], []
    for _ in range(n):
        q = rng.uniform(-1.5, 1.5, 2)
        qd, qdd = (rng.normal(size=2) * 4, rng.normal(size=2) * 30) if moving else (np.zeros(2), np.zeros(2))
        m, c, grav = planar_2r(q, qd, **TWO_R)
        rows.append(regressor_2r(q, qd, qdd))
        tau.append(m @ qdd + c @ qd + grav + rng.normal(size=2) * noise)
    y = np.vstack(rows)
    return np.linalg.lstsq(y, np.concatenate(tau), rcond=None)[0], np.linalg.matrix_rank(y)


def show_bases():
    print("== Mobile bases")
    for chi in (1.0, 1.5, 2.0):
        v, w = skid_steer_twist(-3.0, 3.0, 0.055, 0.40, chi)
        print(f"skid-steer chi={chi}: spin in place at +-3 rad/s -> omega = {w:.4f} rad/s "
              f"({np.degrees(w * 2):.1f} deg in 2 s)")
    a = mecanum_inverse(0.05, 0.15, 0.20)
    print("mecanum sideways 0.3 m/s:", a @ [0, 0.3, 0], " null vector:", np.linalg.svd(a.T)[2][-1] * 2,
          " rank", np.linalg.matrix_rank(a))
    dl, dr = ackermann_angles(1 / 1.0, 0.30, 0.20)
    print(f"Ackermann R = 1 m, wheelbase 0.30, track 0.20: left {np.degrees(dl):.2f}, right {np.degrees(dr):.2f} deg")
    kiwi = np.array([wheel_row(0.15 * np.cos(t), 0.15 * np.sin(t), t + np.pi / 2, 0.0, 0.05)
                     for t in np.radians([60, 180, 300])])
    print("3 omni wheels, forward 0.3 m/s:", kiwi @ [0.3, 0, 0], " turn 1 rad/s:", kiwi @ [0, 0, 1.0])
    e = 0.2
    pose = np.eye(4)
    for step in ([e, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, e], [-e, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, -e]):
        pose = pose @ exp_se3(step)
    print("forward, turn, back, turn back by 0.2: net motion", pose[:2, 3], "m")

    print("== Skid-steer slip factor from friction (wheelbase 0.30, track 0.40, r 0.055, 8 kg)")
    a, half, r, load = 0.15, 0.20, 0.055, 8 * 9.81 / 4
    wheels = [(a, half), (-a, half), (a, -half), (-a, -half)]
    print("closed form chi =", slip_factor(0.30, 0.40))
    for wl, wr in ((-3, 3), (3, 5), (10, 12)):
        v = skid_steer_equilibrium([wl, wl, wr, wr], wheels, [load] * 4, r)
        print(f"wheels {wl:3d} / {wr:3d} rad/s: twist {np.round(v, 5)}, chi = {r * (wr - wl) / (0.40 * v[2]):.4f}")
    for front in (0.5, 0.45, 0.4, 0.35):
        n = 8 * 9.81 / 2 * np.array([front, 1 - front, front, 1 - front])
        v = skid_steer_equilibrium([-3, -3, 3, 3], wheels, n, r)
        print(f"{100 * front:.0f} % of the load on the front axle: chi = {r * 6 / (0.40 * v[2]):.3f}, "
              f"ICR at x = {-v[1] / v[2] + 0.0:+.3f} m")
    chi, mu = slip_factor(0.30, 0.40), 0.8
    force = mu * load * (0.30 / 0.40) / np.sqrt(chi)
    print(f"turning on the spot, mu = 0.8: {force:.2f} N along each wheel, {force * r:.3f} N.m per motor, "
          f"{4 * force * chi * half:.1f} W at 1 rad/s")


def main():
    np.set_printoptions(precision=4, suppress=True)
    show_kinematics()
    show_ik()
    show_singularity()
    show_dynamics()
    show_bases()


if __name__ == "__main__":
    main()
