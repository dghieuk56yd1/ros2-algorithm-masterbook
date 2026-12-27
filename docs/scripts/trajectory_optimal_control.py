#!/usr/bin/env python3
"""Lessons 15.5 and 22.3: trajectory smoothing, time parameterization, anti-windup, LQR, MPC and computed torque.

Run from the repo root to print every number used in the chapter (about 10 s):
    python3 docs/scripts/trajectory_optimal_control.py
    python3 docs/scripts/trajectory_optimal_control.py lqr mpc     # or: poly snap time jerk windup lqr margins
                                                                   #     mpc horizon ctc regulate
Units are SI (m, rad, s, N m). Tracking errors are written in the frame of the path.
Requires numpy.
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import wheel_pid as c2  # noqa: E402
from manipulator_dls_ik import TWO_R, planar_2r  # noqa: E402


# --8<-- [start:poly]
def poly_row(t, n, k):
    """Row r with r @ c = k-th derivative at t of c0 + c1 t + ... + c_{n-1} t^{n-1}."""
    return np.array([math.perm(i, k) * t ** (i - k) if i >= k else 0.0 for i in range(n)])


def boundary_poly(start, end, T):
    """Polynomial that matches `start` and `end` = (q, qd, qdd, ...) at t = 0 and T. Cubic: 2 values, quintic: 3."""
    m = len(start)
    A = np.array([poly_row(t, 2 * m, k) for t in (0.0, T) for k in range(m)])
    return np.linalg.solve(A, np.r_[start, end])


def poly_eval(c, t, k=0):
    return np.array([poly_row(ti, len(c), k) @ c for ti in np.atleast_1d(t)])
# --8<-- [end:poly]


# --8<-- [start:bspline]
def bspline_basis(i, p, u, knots):
    """Cox-de Boor recursion."""
    if p == 0:
        last = knots[i] < knots[i + 1] == knots[-1]
        return float(knots[i] <= u < knots[i + 1] or (last and u == knots[-1]))
    a, b = knots[i + p] - knots[i], knots[i + p + 1] - knots[i + 1]
    left = (u - knots[i]) / a * bspline_basis(i, p - 1, u, knots) if a > 0 else 0.0
    right = (knots[i + p + 1] - u) / b * bspline_basis(i + 1, p - 1, u, knots) if b > 0 else 0.0
    return left + right


def clamped_knots(n, p):
    return np.r_[np.zeros(p), np.linspace(0, 1, n - p + 1), np.ones(p)]


def bspline(ctrl, u, p=3):
    ctrl = np.asarray(ctrl, float)
    knots = clamped_knots(len(ctrl), p)
    return np.array([[bspline_basis(i, p, x, knots) for i in range(len(ctrl))] for x in np.atleast_1d(u)]) @ ctrl


def bspline_derivative(ctrl, p=3):
    """Control points of the derivative: a B-spline of degree p - 1. They bound the velocity (convex hull)."""
    ctrl = np.asarray(ctrl, float)
    knots = clamped_knots(len(ctrl), p)
    gap = knots[p + 1:p + len(ctrl)] - knots[1:len(ctrl)]
    return p * np.diff(ctrl, axis=0) / gap[:, None]
# --8<-- [end:bspline]


# --8<-- [start:minsnap]
def snap_cost(T):
    """Q with c^T Q c = integral of (4th derivative)^2 over [0, T], degree 7."""
    Q = np.zeros((8, 8))
    for i in range(4, 8):
        for j in range(4, 8):
            Q[i, j] = math.perm(i, 4) * math.perm(j, 4) * T ** (i + j - 7) / (i + j - 7)
    return Q


def min_snap(points, times):
    """One axis. points: m + 1 waypoints, times: m durations. Returns (m, 8) coefficients, one row per segment."""
    m = len(times)
    Q = np.zeros((8 * m, 8 * m))
    rows, rhs = [], []

    def add(seg, t, k, value, seg2=None):
        row = np.zeros(8 * m)
        row[8 * seg:8 * seg + 8] = poly_row(t, 8, k)
        if seg2 is not None:                                    # continuity with the start of the next segment
            row[8 * seg2:8 * seg2 + 8] = -poly_row(0.0, 8, k)
        rows.append(row)
        rhs.append(value)

    for s, T in enumerate(times):
        Q[8 * s:8 * s + 8, 8 * s:8 * s + 8] = snap_cost(T)
        add(s, 0.0, 0, points[s])
        add(s, T, 0, points[s + 1])
    for k in (1, 2, 3):                                         # rest to rest, and smooth joints
        add(0, 0.0, k, 0.0)
        add(m - 1, times[-1], k, 0.0)
        for s in range(m - 1):
            add(s, times[s], k, 0.0, s + 1)
    A, b = np.array(rows), np.array(rhs)
    kkt = np.block([[2 * Q, A.T], [A, np.zeros((len(b), len(b)))]])
    return np.linalg.solve(kkt, np.r_[np.zeros(8 * m), b])[:8 * m].reshape(m, 8)
# --8<-- [end:minsnap]


# --8<-- [start:topp]
def blend_path(points, deviation, ds=0.002):
    """Straight segments joined by circular arcs that pass within `deviation` of each corner (as TOTG does).

    Returns q(s), q'(s), q''(s) on a uniform grid of arc length s.
    """
    p = [np.asarray(x, float) for x in points]
    pieces, cursor = [], p[0]
    for a, b, c in zip(p, p[1:], p[2:]):
        u, w = (b - a) / np.linalg.norm(b - a), (c - b) / np.linalg.norm(c - b)
        half = math.acos(np.clip(u @ w, -1, 1)) / 2              # half of the turning angle
        if half < 1e-6:
            continue
        cut = min(np.linalg.norm(b - a) / 2, np.linalg.norm(c - b) / 2,
                  deviation * math.sin(half) / (1 - math.cos(half)))
        r = cut / math.tan(half)
        n = (w - u) / np.linalg.norm(w - u)                     # from the corner towards the circle centre
        start = b - cut * u
        pieces.append(("line", cursor, u, np.linalg.norm(start - cursor), 0.0))
        pieces.append(("arc", b + n * r / math.cos(half), (start, u), 2 * half * r, r))
        cursor = b + cut * w
    end = p[-1] - cursor
    pieces.append(("line", cursor, end / np.linalg.norm(end), np.linalg.norm(end), 0.0))
    q, d1, d2, offset, total = [], [], [], 0.0, sum(x[3] for x in pieces)
    grid = np.linspace(0, total, int(round(total / ds)) + 1)
    for i, (kind, a, b, length, r) in enumerate(pieces):
        last = i == len(pieces) - 1
        s = grid[(grid >= offset - 1e-12) & ((grid < offset + length - 1e-12) | last)] - offset
        if kind == "line":
            q.append(a + s[:, None] * b)
            d1.append(np.tile(b, (len(s), 1)))
            d2.append(np.zeros((len(s), len(a))))
        else:
            x, y = (b[0] - a) / r, b[1]
            co, si = np.cos(s / r)[:, None], np.sin(s / r)[:, None]
            q.append(a + r * (co * x + si * y))
            d1.append(-si * x + co * y)
            d2.append(-(co * x + si * y) / r)
        offset += length
    return grid, np.vstack(q), np.vstack(d1), np.vstack(d2)


def topp(s, d1, d2, v_max, a_max):
    """Time-optimal speed along a fixed path. x = sdot^2, u = sddot, |q' u + q'' x| <= a_max, |q'| sqrt(x) <= v_max."""
    def accel_range(k, x):
        lo, hi = -np.inf, np.inf
        for a, b, lim in zip(d1[k], d2[k], a_max):
            if abs(a) < 1e-9:
                if abs(b) * x > lim * (1 + 1e-9):
                    return 1.0, -1.0                            # empty
                continue
            e1, e2 = (-lim - b * x) / a, (lim - b * x) / a
            lo, hi = max(lo, min(e1, e2)), min(hi, max(e1, e2))
        return lo, hi

    n, h = len(s), s[1] - s[0]
    x_vel = ((np.asarray(v_max) / np.maximum(np.abs(d1), 1e-9)) ** 2).min(axis=1)
    top = np.zeros(n)                                           # largest x from which the end is still reachable
    for k in range(n - 2, -1, -1):
        lo_x, hi_x = 0.0, x_vel[k]
        for _ in range(40):                                     # the feasible x form an interval that contains 0
            x = hi_x if _ == 0 else (lo_x + hi_x) / 2
            lo, hi = accel_range(k, x)
            if lo <= min(hi, (top[k + 1] - x) / (2 * h)):
                lo_x = x
                if x == hi_x:
                    break
            else:
                hi_x = x
        top[k] = lo_x
    x = np.zeros(n)
    for k in range(n - 1):                                      # go forward as hard as allowed
        x[k + 1] = min(top[k + 1], x[k] + 2 * h * accel_range(k, x[k])[1])
    sd = np.sqrt(x)
    t = np.r_[0, np.cumsum(2 * h / np.maximum(sd[1:] + sd[:-1], 1e-12))]
    return t, sd, np.r_[np.diff(x) / (2 * h), 0.0]
# --8<-- [end:topp]


# --8<-- [start:scurve]
def trapezoid_time(d, v, a):
    """Rest-to-rest time with speed and acceleration limits."""
    return d / v + v / a if d >= v * v / a else 2 * math.sqrt(d / a)


def jerk_time(d, v, a, j):
    """Rest-to-rest time with speed, acceleration and jerk limits (symmetric seven-phase profile)."""
    tj, ta = (a / j, a / j + v / a) if v * j >= a * a else (math.sqrt(v / j), 2 * math.sqrt(v / j))
    if d >= v * ta:
        return d / v + ta                                       # v is reached: 2 ta + (d - v ta) / v
    if d >= 2 * a ** 3 / j ** 2:                                # a is reached, v is not
        tj = a / j
        peak = a / 2 * (-tj + math.sqrt(tj * tj + 4 * d / a))
        return 2 * (tj + peak / a)
    return 4 * (d / (2 * j)) ** (1 / 3)                         # four equal phases of full jerk
# --8<-- [end:scurve]


# --8<-- [start:backcalc]
class BackCalcPid(c2.Pid):
    """PID of chapter 8 with back-calculation: the integrator is pulled back by the clipped amount."""

    def __init__(self, tt, **kw):
        super().__init__(**kw)
        self.tt = tt                                            # tracking time constant [s], tt >= dt

    def update(self, target, meas, dt, ff=0.0, lo=-1.0, hi=1.0):
        e = target - meas
        if self.prev is not None:
            self.d += dt / (self.d_tau + dt) * (-(meas - self.prev) / dt - self.d)
        self.prev = meas
        raw = ff + self.kp * e + self.i + self.kd * self.d
        out = c2.clamp(raw, lo, hi)
        self.i += dt * (self.ki * e + (out - raw) / self.tt)
        return out
# --8<-- [end:backcalc]


# --8<-- [start:lqr]
def care(A, B, Q, R):
    """Continuous Riccati equation from the stable eigenvectors of the Hamiltonian. Returns K, P."""
    n = len(A)
    G = B @ np.linalg.solve(R, B.T)
    lam, V = np.linalg.eig(np.block([[A, -G], [-Q, -A.T]]))
    V = V[:, lam.real < 0]                                      # n stable eigenvectors [X; Y]
    P = np.real(V[n:] @ np.linalg.inv(V[:n]))
    return np.linalg.solve(R, B.T @ P), (P + P.T) / 2


def dare(A, B, Q, R, tol=1e-12):
    """Discrete Riccati equation by value iteration. Returns K, P, iterations."""
    P = Q.copy()
    for k in range(100000):
        K = np.linalg.solve(R + B.T @ P @ B, B.T @ P @ A)
        P_new = Q + A.T @ P @ (A - B @ K)
        if np.abs(P_new - P).max() < tol * np.abs(P_new).max():
            return K, P_new, k + 1
        P = P_new
    raise RuntimeError("no convergence: is (A, B) stabilizable?")


def lateral_model(v, T=None):
    """Errors (e_y, e_theta) with input u = w - v kappa. Continuous, or exact zero-order hold for period T."""
    A, B = np.array([[0.0, v], [0.0, 0.0]]), np.array([[0.0], [1.0]])
    if T is None:
        return A, B
    return np.eye(2) + A * T, np.array([[v * T * T / 2], [T]])
# --8<-- [end:lqr]


# --8<-- [start:margins]
def loop_margins(A, B, K, w=np.logspace(-3, 3, 200001)):
    """Single input, continuous loop L(s) = K (sI - A)^-1 B: phase margin, delay margin, min |1 + L|, crossover."""
    lam, V = np.linalg.eig(np.asarray(A, complex) + 1e-9 * np.diag(np.arange(len(A))))
    L = ((K @ V)[0] * np.linalg.solve(V, np.asarray(B, complex))[:, 0] / (1j * w[:, None] - lam)).sum(1)
    k = int(np.flatnonzero(np.abs(L) >= 1)[-1])                 # last crossing of |L| = 1
    phase = math.pi + np.angle(L[k])
    phase = phase - 2 * math.pi if phase > math.pi else phase
    return phase, phase / w[k], float(np.abs(1 + L).min()), float(w[k])
# --8<-- [end:margins]


# --8<-- [start:mpc]
def solve_qp(H, q, G, lo, hi, rho=1.0, iters=4000, eps=1e-7):
    """min 1/2 z^T H z + q^T z subject to lo <= G z <= hi, by ADMM (the splitting that OSQP uses)."""
    F = np.linalg.inv(H + rho * G.T @ G)                        # one factorization, reused in every iteration
    y = np.zeros(len(lo))
    s = np.clip(np.zeros(len(lo)), lo, hi)
    for k in range(iters):
        z = F @ (G.T @ (rho * s - y) - q)
        Gz = G @ z
        s_old, s = s, np.clip(Gz + y / rho, lo, hi)
        y = y + rho * (Gz - s)
        if np.abs(Gz - s).max() < eps and rho * np.abs(G.T @ (s - s_old)).max() < eps * 100:
            break
    return z, k + 1


class LinearMpc:
    """Condensed MPC: the states are eliminated, only the N inputs stay as unknowns."""

    def __init__(self, A, B, Q, R, N, u_max, x_max, Pf):
        n, m = B.shape
        self.Phi = np.vstack([np.linalg.matrix_power(A, i + 1) for i in range(N)])       # X = Phi x0 + Gam U
        self.Gam = np.zeros((n * N, m * N))
        for i in range(N):
            for j in range(i + 1):
                self.Gam[n * i:n * (i + 1), m * j:m * (j + 1)] = np.linalg.matrix_power(A, i - j) @ B
        Qb = np.kron(np.eye(N), Q)
        Qb[-n:, -n:] = Pf                                       # terminal cost
        self.H = self.Gam.T @ Qb @ self.Gam + np.kron(np.eye(N), R)
        self.F = self.Gam.T @ Qb @ self.Phi
        self.u_max, self.x_lim, self.N, self.m = u_max, np.tile(x_max, N), N, m
        self.rho = float(np.sqrt(np.linalg.eigvalsh(self.H)[[0, -1]].prod()))

    def __call__(self, x0):
        free = self.Phi @ x0                                    # response with zero input
        bounded = np.isfinite(self.x_lim)
        G = np.vstack([np.eye(self.N * self.m), self.Gam[bounded]])
        lim = np.r_[np.full(self.N * self.m, self.u_max), self.x_lim[bounded]]
        off = np.r_[np.zeros(self.N * self.m), free[bounded]]
        U, self.iterations = solve_qp(self.H, self.F @ x0, G, -lim - off, lim - off, self.rho)
        return U[:self.m]
# --8<-- [end:mpc]


# --8<-- [start:softmpc]
def state_duals(mpc, x0):
    """Hard-constrained plan and the multipliers of its active state limits."""
    rows = np.flatnonzero(np.isfinite(mpc.x_lim))
    G = np.vstack([np.eye(mpc.N * mpc.m), mpc.Gam[rows]])
    lim = np.r_[np.full(mpc.N * mpc.m, mpc.u_max), mpc.x_lim[rows]]
    off = np.r_[np.zeros(mpc.N * mpc.m), (mpc.Phi @ x0)[rows]]
    U, _ = solve_qp(mpc.H, mpc.F @ x0, G, -lim - off, lim - off, mpc.rho, iters=40000)
    active = np.flatnonzero(np.abs(np.abs(G @ U + off) - lim) < 1e-5)
    dual = np.zeros(len(lim))                                   # stationarity: H U + F x0 + G^T dual = 0
    dual[active] = np.linalg.lstsq(G[active].T, -(mpc.H @ U + mpc.F @ x0), rcond=None)[0]
    return U, np.abs(dual[mpc.N * mpc.m:])


def soft_mpc(mpc, x0, weight):
    """The same MPC with softened state limits: |x| <= x_max + s, s >= 0, cost + weight * s."""
    n_u, rows = mpc.N * mpc.m, np.flatnonzero(np.isfinite(mpc.x_lim))
    n_s = len(rows)
    free, lim, Gx = (mpc.Phi @ x0)[rows], mpc.x_lim[rows], mpc.Gam[rows]
    H = np.block([[mpc.H, np.zeros((n_u, n_s))], [np.zeros((n_s, n_u)), 1e-3 * np.eye(n_s)]])
    I, Z, big = np.eye(n_s), np.zeros((n_s, n_u)), np.full(n_s, np.inf)
    G = np.vstack([np.eye(n_u, n_u + n_s), np.hstack([Gx, -I]), np.hstack([Gx, I]), np.hstack([Z, I])])
    lo = np.r_[np.full(n_u, -mpc.u_max), -big, -lim - free, np.zeros(n_s)]
    hi = np.r_[np.full(n_u, mpc.u_max), lim - free, big, big]
    z, k = solve_qp(H, np.r_[mpc.F @ x0, np.full(n_s, weight)], G, lo, hi, mpc.rho, iters=40000)
    return z[:n_u], z[n_u:], k
# --8<-- [end:softmpc]


# --8<-- [start:nmpc]
class NonlinearMpc:
    """Sequential QP on the unicycle: linearise the rollout, solve a box QP, repeat, keep the plan for the next call."""

    def __init__(self, v, T, N, q, r, u_max, qf, sweeps=3):
        self.v, self.T, self.N, self.u_max, self.sweeps = v, T, N, u_max, sweeps
        self.w = np.sqrt(np.r_[np.tile(q, N - 1), qf, np.full(N, r)])
        self.u = np.zeros(N)

    def residual(self, x0, u):
        y, th, out = x0[0], x0[1], []
        for w in u:                                             # exact arc for a constant yaw rate
            half = w * self.T / 2
            y += self.v * self.T * math.sin(th + half) * np.sinc(half / math.pi)
            th += w * self.T
            out += [y, th]
        return self.w * np.r_[out, u]

    def __call__(self, x0):
        for _ in range(self.sweeps):
            r = self.residual(x0, self.u)
            J = np.stack([(self.residual(x0, self.u + h) - r) / 1e-6 for h in 1e-6 * np.eye(self.N)], axis=1)
            H = J.T @ J
            rho = float(np.sqrt(np.linalg.eigvalsh(H)[[0, -1]].prod()))
            step, _ = solve_qp(H, J.T @ r, np.eye(self.N), -self.u_max - self.u, self.u_max - self.u, rho)
            self.u = np.clip(self.u + step, -self.u_max, self.u_max)
        out = self.u[0]
        self.u = np.r_[self.u[1:], self.u[-1]]
        return out
# --8<-- [end:nmpc]


# --8<-- [start:ctc]
def computed_torque(q, qd, ref, wn, model=TWO_R):
    """tau = M (qdd_ref + Kd ed + Kp e) + C qd + g with Kp = wn^2, Kd = 2 wn: every joint critically damped."""
    qr, qdr, qddr = ref
    M, C, g = planar_2r(q, qd, **model)
    return M @ (qddr + 2 * wn * (qdr - qd) + wn ** 2 * (qr - q)) + C @ qd + g


def joint_pd(q, qd, ref, wn, model=TWO_R, gravity=False):
    """Independent joints: the same gains scaled by the constant inertia diag(M) at q2 = 90 deg."""
    qr, qdr, _ = ref
    m = np.diag(planar_2r(np.array([0.0, math.pi / 2]), np.zeros(2), **model)[0])
    tau = m * (2 * wn * (qdr - qd) + wn ** 2 * (qr - q))
    return tau + planar_2r(q, qd, **model)[2] if gravity else tau


def simulate_arm(control, seconds=4.0, dt=0.002, sub=4, plant=TWO_R, period=1.0):
    """The arm follows a fast sine in both joints. Returns the joint errors [rad]."""
    w = 2 * math.pi / period
    amp, mid = np.array([0.6, 0.8]), np.array([0.8, -0.6])

    def ref(t):
        return mid + amp * math.sin(w * t), amp * w * math.cos(w * t), -amp * w * w * math.sin(w * t)

    def f(x, tau):
        M, C, g = planar_2r(x[:2], x[2:], **plant)
        return np.r_[x[2:], np.linalg.solve(M, tau - C @ x[2:] - g)]

    x, err = np.r_[ref(0)[0], ref(0)[1]], []
    for k in range(int(seconds / dt)):
        r = ref(k * dt)
        err.append(r[0] - x[:2])
        tau = control(x[:2], x[2:], r)                          # torque held for one control period
        h = dt / sub
        for _ in range(sub):
            k1 = f(x, tau)
            k2 = f(x + h / 2 * k1, tau)
            k3 = f(x + h / 2 * k2, tau)
            x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + f(x + h * k3, tau))
    return np.array(err)
# --8<-- [end:ctc]


# --8<-- [start:regulate]
def regulate(target, wn, gravity=True, seconds=3.0, dt=1e-4, model=TWO_R):
    """PD to a fixed pose, with or without gravity compensation. Returns the final error [rad] and V(t)."""
    m = np.diag(planar_2r(np.array([0.0, math.pi / 2]), np.zeros(2), **model)[0])
    kp, kd = m * wn ** 2, m * 2 * wn
    q, qd, V = np.zeros(2), np.zeros(2), []
    for _ in range(int(seconds / dt)):
        M, C, g = planar_2r(q, qd, **model)
        e = target - q
        V.append(0.5 * qd @ M @ qd + 0.5 * e @ (kp * e))        # kinetic energy + energy of the virtual springs
        tau = kp * e - kd * qd + (g if gravity else 0)
        qd = qd + dt * np.linalg.solve(M, tau - C @ qd - g)
        q = q + dt * qd
    return target - q, np.array(V)


def model_error_bound(wn, plant, model=TWO_R, period=1.0):
    """Largest |d| along the reference and the bound |e| <= |d| / wn^2 of a critically damped joint."""
    w, amp, mid = 2 * math.pi / period, np.array([0.6, 0.8]), np.array([0.8, -0.6])
    d = []
    for t in np.linspace(0, period, 400, endpoint=False):
        q, qd, qdd = mid + amp * math.sin(w * t), amp * w * math.cos(w * t), -amp * w * w * math.sin(w * t)
        (M, C, g), (Mh, Ch, gh) = planar_2r(q, qd, **plant), planar_2r(q, qd, **model)
        d.append(np.linalg.solve(Mh, (M - Mh) @ qdd + (C - Ch) @ qd + g - gh))
    peak = np.abs(d).max(0)
    return peak, peak / wn ** 2
# --8<-- [end:regulate]


# ---------------------------------------------------------------- printed sections
def show_poly():
    print("15.5 one joint from 0 to 1 rad in 2 s, rest to rest")
    d, T, t = 1.0, 2.0, np.linspace(0, 2, 2001)
    for name, m in (("cubic", 2), ("quintic", 3), ("septic", 4)):
        c = boundary_poly([0.0] * m, [d] + [0.0] * (m - 1), T)
        v, a, j = (np.abs(poly_eval(c, t, k)) for k in (1, 2, 3))
        print(f"  {name:8s} coefficients {np.round(c, 4) + 0.0}; peak v {v.max():.4f}, a {a.max():.4f}, "
              f"jerk {j.max():.3f}; a at start {a[0]:.3f}, jerk at start {j[0]:.3f}")
    ctrl = np.array([[0, 0], [0.5, 0], [1.0, 0], [1.0, 0.5], [1.0, 1.0]])
    u = np.linspace(0, 1, 401)
    p = bspline(ctrl, u)
    print(f"  cubic B-spline over an L-shaped control polygon: closest to the corner "
          f"{np.linalg.norm(p - [1, 0], axis=1).min():.3f} m, basis at u = 0.5 "
          f"{np.round([bspline_basis(i, 3, 0.5, clamped_knots(5, 3)) for i in range(5)], 4)}")


def show_snap():
    print("15.5 minimum snap through (0,0) (1,0) (1,1) (2,1), segment times 1 s")
    pts, T = np.array([[0, 0], [1, 0], [1, 1], [2, 1]], float), [1.0, 1.0, 1.0]
    cs = [min_snap(pts[:, a], T) for a in (0, 1)]
    J = sum(c[s] @ snap_cost(T[s]) @ c[s] for c in cs for s in range(3))
    v = np.hypot(*(np.concatenate([poly_eval(c[s], np.linspace(0, 1, 101), 1) for s in range(3)]) for c in cs))
    jump = max(abs(poly_eval(c[s], 1.0, k)[0] - poly_eval(c[s + 1], 0.0, k)[0]) for c in cs for s in (0, 1) for k in (4, 5, 6))
    print(f"  snap cost {J:.0f}, top speed {v.max():.2f} m/s, speed at the middle points "
          f"{[round(float(np.hypot(*(poly_eval(c[s], 0.0, 1)[0] for c in cs))), 2) for s in (1, 2)]}, "
          f"largest jump of derivatives 4 to 6 {jump:.1e}")
    cs2 = [min_snap(pts[:, a], [2.0] * 3) for a in (0, 1)]
    J2 = sum(c[s] @ snap_cost(2.0) @ c[s] for c in cs2 for s in range(3))
    print(f"  times doubled: cost divided by {J / J2:.1f} (2^7 = 128)")
    stop = [np.array([boundary_poly([a, 0, 0, 0], [b, 0, 0, 0], 1.0) for a, b in zip(pts[:-1, k], pts[1:, k])]) for k in (0, 1)]
    Js = sum(c[s] @ snap_cost(1.0) @ c[s] for c in stop for s in range(3))
    print(f"  stopping at every point costs {Js:.0f}, {Js / J:.1f} times more")


# repo C: joint_limits.yaml:1-9, joints 1 and 2 with both scaling factors 0.3
V_C, A_C = 0.3 * np.array([1.5, 1.0]), 0.3 * np.array([3.0, 2.0])


def show_time():
    print("15.5 time parameterization with joint 1 and 2 of repo C, limits scaled by 0.3:", V_C, "rad/s,", A_C, "rad/s^2")
    line = [(0, 0), (1.0, 0.5)]
    s, q, d1, d2 = blend_path(line, 0.1)
    t, sd, u = topp(s, d1, d2, V_C, A_C)
    exact = max(trapezoid_time(1.0, *x) if i == 0 else trapezoid_time(0.5, *x) for i, x in enumerate(zip(V_C, A_C)))
    print(f"  straight line: {t[-1]:.4f} s, slowest joint alone (trapezoid) {exact:.4f} s")
    pts = [(0, 0), (0.8, 0), (0.8, 0.6)]
    stop = trapezoid_time(0.8, V_C[0], A_C[0]) + trapezoid_time(0.6, V_C[1], A_C[1])
    print(f"  corner path, stopping at the corner: {stop:.3f} s")
    for dev in (0.01, 0.05, 0.1):
        s, q, d1, d2 = blend_path(pts, dev)
        t, sd, u = topp(s, d1, d2, V_C, A_C)
        qdd = d1 * u[:, None] + d2 * (sd ** 2)[:, None]
        print(f"    blend {dev:.2f} rad: {t[-1]:.3f} s, speed in the corner {sd[np.abs(d2).max(axis=1) > 0].min():.3f} "
              f"rad/s, peak |a| / limit {np.abs(qdd[1:-1] / A_C).max():.3f}")
    print("  jerk limit, joint 1 moves 1 rad:")
    for j in (np.inf, 1000.0, 10.0, 3.0, 1.0):
        T = trapezoid_time(1.0, V_C[0], A_C[0]) if j == np.inf else jerk_time(1.0, V_C[0], A_C[0], j)
        print(f"    jerk {j:6.0f} rad/s^3: {T:.3f} s")


def show_windup():
    print("22.3 wheel blocked for 0.8 s at 3.636 rad/s, motor of chapter 8")

    class Loop:
        def __init__(self, pid):
            self.pid = pid

        def update(self, target, meas, dt):
            return self.pid.update(target, meas, dt, c2.feedforward(target), 0.0, 1.0)

    class Naive(c2.Pid):                                        # integrates without looking at the limits
        def update(self, target, meas, dt, ff=0.0, lo=-1.0, hi=1.0):
            return c2.clamp(super().update(target, meas, dt, ff, -1e9, 1e9), lo, hi)

    target = 3.6364
    big = dict(i_max=1e9)
    cases = [("no anti-windup", Naive(**big)), ("clamping (chapter 8)", c2.Pid(**big))]
    cases += [(f"back-calculation {tt:.2f} s", BackCalcPid(tt, **big)) for tt in (0.02, 0.1, 0.5)]
    for name, pid in cases:
        t, w = c2.simulate(Loop(pid), lambda x: target, 4.0, blocked=lambda x: 1.0 <= x < 1.8)[:2]
        t, w = np.asarray(t), np.asarray(w)
        after = t >= 1.8
        extra = np.clip(w[after] - target, 0, None).sum() * (t[1] - t[0]) * 0.055
        print(f"  {name:24s}: peak {w[after].max():.2f} rad/s, extra travel {1e3 * extra:4.0f} mm, "
              f"settled {c2.settle_time(t, w, target, 0.05 * target, 1.8):.2f} s after release")


def bryson(ey=0.05, eth=0.2, w=0.4):
    """Weights 1 / (largest acceptable value)^2."""
    return np.diag([1 / ey ** 2, 1 / eth ** 2]), np.array([[1 / w ** 2]])


def show_lqr():
    v, T = 0.2, 0.1
    A, B = lateral_model(v)
    Q, R = bryson()
    K, P = care(A, B, Q, R)
    k1 = math.sqrt(Q[0, 0] / R[0, 0])
    k2 = math.sqrt(Q[1, 1] / R[0, 0] + 2 * v * k1)
    wn = math.sqrt(v * K[0, 0])
    print(f"22.3 lateral LQR at v = 0.2 m/s: K = {K[0].round(4)}, closed form ({k1:.4f}, {k2:.4f}), "
          f"wn {wn:.3f} rad/s, damping {K[0, 1] / (2 * wn):.3f}")
    Ad, Bd = lateral_model(v, T)
    Kd, Pd, it = dare(Ad, Bd, Q * T, R * T)
    print(f"  discrete, 10 Hz: K = {Kd[0].round(4)} after {it} iterations, "
          f"closed-loop |z| {np.abs(np.linalg.eigvals(Ad - Bd @ Kd)).round(4)}")
    L = 0.3
    Kpp, _ = care(A, B, np.diag([4 * v * v / L ** 4, 1e-12]), np.eye(1))
    print(f"  Pure Pursuit, L = 0.3: gains (2v/L^2, 2v/L) = ({2 * v / L ** 2:.4f}, {2 * v / L:.4f}); "
          f"LQR with q_y/r = 4 v^2/L^4, q_theta = 0: {Kpp[0].round(4)}")


def drive_error(policy, e0, v=0.2, T=0.1, seconds=20.0, w_max=0.4):
    """Unicycle against a straight path; returns lateral and heading error and the yaw rate."""
    y, th, log = e0[0], e0[1], []
    for _ in range(int(seconds / T)):
        w = float(np.clip(policy(np.array([y, th])), -w_max, w_max))
        log.append((y, th, w))
        half = w * T / 2
        y += v * T * math.sin(th + half) * np.sinc(half / math.pi)
        th += w * T
    return np.array(log)


def show_mpc():
    v, T, N = 0.5, 0.1, 25
    Q, R = bryson()
    A, B = lateral_model(v, T)
    K, P, _ = dare(A, B, Q, R)
    free = LinearMpc(A, B, Q, R, N, np.inf, [np.inf, np.inf], P)
    x0 = np.array([0.05, 0.1])
    U = -np.linalg.solve(free.H, free.F @ x0)
    print(f"22.3 MPC, v = {v} m/s, N = {N}, 10 Hz, K = {K[0].round(3)}: without constraints u0 = {U[0]:.6f}, LQR gives {-(K @ x0)[0]:.6f}")
    print(f"  size of the QP: {free.H.shape[0]} unknowns, condition number of H {np.linalg.cond(free.H):.0f}")
    mpc = LinearMpc(A, B, Q, R, N, 0.4, [np.inf, 0.6], P)
    nmpc = NonlinearMpc(v, T, N, np.diag(Q), R[0, 0], 0.4, np.diag(P))
    policies = (("LQR, clipped", lambda e: -(K @ e)[0]), ("linear MPC", lambda e: mpc(e)[0]), ("nonlinear MPC", nmpc))
    for e0 in ((0.3, 0.0), (1.0, 0.0)):
        for name, p in policies:
            log = drive_error(p, e0, v)
            y = np.abs(log[:, 0])
            settled = np.flatnonzero(y > 0.02)
            cost = (log[:, 0] ** 2 * Q[0, 0] + log[:, 1] ** 2 * Q[1, 1] + log[:, 2] ** 2 * R[0, 0]).sum()
            print(f"  start {e0[0]:.2f} m off, {name:13s}: within 20 mm after {(settled[-1] + 1) * T:4.1f} s, "
                  f"overshoot {1e3 * max(0.0, -log[:, 0].min()):4.0f} mm, largest heading error {np.abs(log[:, 1]).max():.2f} rad, "
                  f"at the yaw limit {100 * np.mean(np.abs(log[:, 2]) > 0.399):3.0f} %, cost {cost:6.0f}")


def show_ctc():
    print("22.3 2R arm of chapter 19, 1 Hz sine of 34 and 46 deg, torque updated at 500 Hz, wn = 20 rad/s")
    heavy = dict(TWO_R, m2=TWO_R["m2"] * 1.3)
    cases = [("joint PD", lambda q, qd, r: joint_pd(q, qd, r, 20.0), TWO_R),
             ("joint PD + gravity", lambda q, qd, r: joint_pd(q, qd, r, 20.0, gravity=True), TWO_R),
             ("computed torque", lambda q, qd, r: computed_torque(q, qd, r, 20.0), TWO_R),
             ("computed torque, link 2 30 % heavier", lambda q, qd, r: computed_torque(q, qd, r, 20.0), heavy)]
    for name, c, plant in cases:
        e = np.degrees(simulate_arm(c, plant=plant)[500:])
        print(f"  {name:38s}: RMS error {np.sqrt((e ** 2).mean(0)).round(3)} deg, peak {np.abs(e).max(0).round(3)} deg")
    q, qd = np.radians([30.0, 45.0]), np.array([1.0, -0.5])
    ref = (np.radians([32.0, 44.0]), np.array([1.2, -0.4]), np.array([2.0, 1.0]))
    M, C, g = planar_2r(q, qd, **TWO_R)
    acc = ref[2] + 40 * (ref[1] - qd) + 400 * (ref[0] - q)
    print(f"  worked example: commanded acceleration {acc.round(3)}, M a {(M @ acc).round(4)}, C qd {(C @ qd).round(5)}, "
          f"g {g.round(4)}, torque {computed_torque(q, qd, ref, 20.0).round(4)} N m")


def show_margins():
    A, B = lateral_model(0.2)
    K, _ = care(A, B, *bryson())
    for name, gain in (("LQR", K), ("Pure Pursuit, L = 0.3", np.array([[2 * 0.2 / 0.09, 2 * 0.2 / 0.3]]))):
        pm, dm, dist, wc = loop_margins(A, B, gain)
        print(f"22.3 margins at 0.2 m/s, {name}: crossover {wc:.2f} rad/s, phase margin {math.degrees(pm):.1f} deg, "
              f"delay margin {dm:.3f} s, min |1 + L| {dist:.4f}")
    for r in (6.25, 0.625, 0.0625):
        K, _ = care(A, B, bryson()[0], np.array([[r]]))
        pm, dm, dist, wc = loop_margins(A, B, K)
        print(f"  r = {r:7.4f}: K = {K[0].round(2)}, crossover {wc:6.2f} rad/s, phase margin {math.degrees(pm):.1f} deg, "
              f"delay margin {1e3 * dm:.0f} ms, min |1 + L| {dist:.4f}")


def show_horizon():
    v, T = 0.5, 0.1
    Q, R = bryson()
    A, B = lateral_model(v, T)
    K, P, _ = dare(A, B, Q, R)
    for N in (1, 2, 3, 5, 10, 25):
        out = []
        for Pf in (np.zeros((2, 2)), Q, P):
            m = LinearMpc(A, B, Q, R, N, np.inf, [np.inf, np.inf], Pf)
            Kn = np.linalg.solve(m.H, m.F)[0]
            out.append(np.abs(np.linalg.eigvals(A - B @ Kn[None])).max())
        print(f"22.3 horizon N = {N:2d}: largest |z| with terminal cost 0: {out[0]:.3f}, Q: {out[1]:.3f}, P: {out[2]:.3f}")
    mpc = LinearMpc(A, B, Q, R, 25, 0.4, [np.inf, 0.6], P)
    for th in (0.55, 0.9):
        x0 = np.array([0.3, th])
        u = mpc(x0)[0]
        print(f"  heading {th} rad, limit 0.6: hard limits u0 = {u:+.3f} after {mpc.iterations} iterations", end="")
        for weight in (10.0, 1e4):
            U, s, k = soft_mpc(mpc, x0, weight)
            print(f"; soft {weight:g}: u0 = {U[0]:+.3f}, largest slack {s.max():.3f}, active {int((s > 1e-3).sum())} steps, {k} it", end="")
        print()


    x0 = np.array([1.5, -0.5])
    U, dual = state_duals(mpc, x0)
    print(f"  start (1.5 m, -0.5 rad): largest multiplier of |heading| <= 0.6 is {dual.max():.0f}", end="")
    for weight in (100, 500, 600, 1000):
        Us, s, _ = soft_mpc(mpc, x0, weight)
        print(f"; weight {weight}: largest slack {s.max():.3f}, plan differs by {np.abs(Us - U).max():.3f}", end="")
    print()


def show_regulate():
    target = np.radians([60.0, 30.0])
    for gravity in (True, False):
        e, V = regulate(target, 20.0, gravity)
        print(f"22.3 PD to (60, 30) deg, gravity compensation {gravity}: final error {np.degrees(e).round(3)} deg, "
              f"energy {V[0]:.3f} -> {V[-1]:.2e} J, largest rise {np.diff(V).max():.1e} J")
    m = np.diag(planar_2r(np.array([0.0, math.pi / 2]), np.zeros(2), **TWO_R)[0])
    q = target - regulate(target, 20.0, False)[0]
    print(f"  g(q) / Kp at the resting pose: {np.degrees(planar_2r(q, np.zeros(2), **TWO_R)[2] / (400 * m)).round(3)} deg")
    heavy = dict(TWO_R, m2=TWO_R["m2"] * 1.3)
    for wn in (10.0, 20.0, 40.0):
        d, bound = model_error_bound(wn, heavy)
        e = np.degrees(simulate_arm(lambda q, qd, r: computed_torque(q, qd, r, wn), plant=heavy)[500:])
        print(f"  link 2 30 % heavier, wn = {wn:.0f}: |d| <= {d.round(1)} rad/s^2, bound {np.degrees(bound).round(2)} deg, "
              f"measured peak {np.abs(e).max(0).round(2)} deg")


def show_jerk():
    v, a, j = 0.45, 0.9, 10.0
    ta = a / j + v / a
    print(f"15.5 jerk limits v = {v}, a = {a}, j = {j}: a reached above {2 * a ** 3 / j ** 2:.4f} rad, v above {v * ta:.4f} rad")
    for d in (0.005, 0.05, 0.2, 1.0):
        print(f"  {d:5.3f} rad: {jerk_time(d, v, a, j):.3f} s, without jerk limit {trapezoid_time(d, v, a):.3f} s")


SECTIONS = dict(poly=show_poly, snap=show_snap, time=show_time, jerk=show_jerk, windup=show_windup, lqr=show_lqr,
                margins=show_margins, mpc=show_mpc, horizon=show_horizon, ctc=show_ctc, regulate=show_regulate)

if __name__ == "__main__":
    for name in sys.argv[1:] or SECTIONS:
        SECTIONS[name]()
