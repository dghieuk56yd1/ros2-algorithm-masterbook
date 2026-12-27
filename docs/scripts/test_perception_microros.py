"""Tests of perception_microros.py (chapters 10 and 21).

    python3 -m pytest -q docs/scripts/test_perception_microros.py
Comparisons with OpenCV are skipped when cv2 is missing.
"""
import math

import numpy as np
import pytest

import perception_microros as pm
from handeye_axxb import inv, make, rot_exp, rot_log


# ---------------------------------------------------------------- camera, calibration, PnP
def test_undistort_inverts_distort():
    uv = np.stack(np.meshgrid(np.linspace(0, 640, 9), np.linspace(0, 480, 7)), -1).reshape(-1, 2)
    xy = pm.undistort(pm.K_CAM, pm.DIST, uv, iters=30)
    back = pm.project(pm.K_CAM, pm.DIST, np.eye(4), np.column_stack([xy, np.ones(len(xy))]))
    assert np.abs(back - uv).max() < 1e-6


def test_homography_maps_the_plane():
    rng = np.random.default_rng(0)
    H = np.array([[1.1, 0.1, 30], [-0.2, 0.9, 10], [1e-3, -2e-3, 1]])
    a = rng.uniform(0, 100, (20, 2))
    b = np.column_stack([a, np.ones(20)]) @ H.T
    assert np.allclose(pm.homography(a, b[:, :2] / b[:, 2:]), H, atol=1e-8)


def test_zhang_closed_form_is_exact_without_distortion_and_noise():
    b, X = pm.board_points(), None
    X = np.column_stack([b, np.zeros(len(b))])
    rng = np.random.default_rng(1)
    poses = [make(rot_exp(np.append(rng.uniform(-0.6, 0.6, 2), 0.1 * k)), [0.01, -0.02, 0.4 + 0.05 * k]) for k in range(4)]
    Hs = [pm.homography(b, pm.project(pm.K_CAM, 0 * pm.DIST, T, X)) for T in poses]
    K = pm.zhang_intrinsics(Hs)
    assert np.allclose(K, pm.K_CAM, atol=1e-4)
    T = pm.pose_from_homography(np.linalg.inv(K) @ Hs[2])
    assert np.allclose(T, poses[2], atol=1e-6)


def test_calibration_with_distortion_and_noise():
    b, views = pm.board_views(np.random.default_rng(1), 8)
    start, p, d, rms, sigma = pm.calibrate(b, views)
    assert np.abs(p[:2] - 764).max() < 4 * sigma[:2].max() and sigma[0] < 4
    assert np.abs(p[:2] - 764).max() < abs(start[0, 0] - 764)
    assert abs(d[0] + 0.30) < 0.05
    assert 0.2 < rms < 0.32                                     # noise 0.2 px per axis: 0.28 px per point


def test_calibration_against_opencv():
    cv2 = pytest.importorskip("cv2")
    b, views = pm.board_views(np.random.default_rng(2), 8)
    X = np.column_stack([b, np.zeros(len(b))]).astype(np.float32)
    rms, K, D, _, _ = cv2.calibrateCamera([X] * 8, [v.astype(np.float32).reshape(-1, 1, 2) for v in views], pm.SIZE,
                                          None, None, flags=cv2.CALIB_FIX_K3)
    _, p, d, ours, _ = pm.calibrate(b, views)
    assert np.allclose(p, [K[0, 0], K[1, 1], K[0, 2], K[1, 2]], atol=0.05)
    assert np.allclose(d[:4], np.ravel(D)[:4], atol=2e-3)
    assert ours == pytest.approx(rms, abs=1e-3)


def test_projection_and_undistortion_against_opencv():
    cv2 = pytest.importorskip("cv2")
    X = pm.scene_points(np.random.default_rng(3), 30)
    uv = pm.project(pm.K_CAM, pm.DIST, pm.T_OBJ, X)
    ref, _ = cv2.projectPoints(X, rot_log(pm.T_OBJ[:3, :3]), pm.T_OBJ[:3, 3], pm.K_CAM, pm.DIST)
    assert np.abs(ref.reshape(-1, 2) - uv).max() < 1e-9
    und = cv2.undistortPoints(uv.reshape(-1, 1, 2), pm.K_CAM, pm.DIST).reshape(-1, 2)
    assert np.abs(und - pm.undistort(pm.K_CAM, pm.DIST, uv)).max() < 1e-4


def test_epnp_exact_and_refinement():
    rng = np.random.default_rng(4)
    for n in (6, 8, 40):
        for _ in range(10):
            X = pm.scene_points(rng, n)
            T = make(rot_exp(rng.uniform(-1, 1, 3)), [*rng.uniform(-0.05, 0.05, 2), rng.uniform(0.25, 0.6)])
            xy = pm.undistort(pm.K_CAM, 0 * pm.DIST, pm.project(pm.K_CAM, 0 * pm.DIST, T, X))
            assert np.allclose(pm.refine_pose(pm.epnp(X, xy), X, xy), T, atol=1e-6)
            assert max(pm.pose_error(pm.epnp(X, xy), T)) < 0.01


def test_epnp_against_opencv_with_noise():
    cv2 = pytest.importorskip("cv2")
    ours, theirs = [], []
    for seed in range(30):
        rng = np.random.default_rng(seed)
        X = pm.scene_points(rng, 20)
        uv = pm.project(pm.K_CAM, 0 * pm.DIST, pm.T_OBJ, X) + rng.normal(0, 0.5, (20, 2))
        _, r, t = cv2.solvePnP(X, uv, pm.K_CAM, None, flags=cv2.SOLVEPNP_EPNP)
        theirs.append(pm.pose_error(make(rot_exp(r.ravel()), t.ravel())))
        ours.append(pm.pose_error(pm.epnp(X, pm.undistort(pm.K_CAM, 0 * pm.DIST, uv))))
    assert (np.median(ours, axis=0) < 1.3 * np.median(theirs, axis=0) + [0.02, 0.02]).all()


def test_ransac_finds_the_inliers():
    rng = np.random.default_rng(5)
    X = pm.scene_points(rng, 50)
    uv = pm.project(pm.K_CAM, pm.DIST, pm.T_OBJ, X) + rng.normal(0, 0.5, (50, 2))
    uv[:15] = rng.uniform((0, 0), pm.SIZE, (15, 2))
    T, ok, _ = pm.pnp_ransac(X, pm.undistort(pm.K_CAM, pm.DIST, uv), 2.5 / 764, rng)
    assert ok[:15].sum() <= 1 and ok[15:].sum() >= 33
    deg, mm = pm.pose_error(T)
    assert deg < 0.5 and mm < 1.0


def test_p3p_contains_the_true_pose_and_all_solutions_fit():
    for seed in range(200):
        X = pm.scene_points(np.random.default_rng(seed), 3)
        P = X @ pm.T_OBJ[:3, :3].T + pm.T_OBJ[:3, 3]
        xy = P[:, :2] / P[:, 2:]
        found = pm.p3p(X, xy)
        assert 1 <= len(found) <= 4 and min(pm.pose_error(T)[1] for T in found) < 1e-2
        for T in found:
            Q = X @ T[:3, :3].T + T[:3, 3]
            assert np.allclose(Q[:, :2] / Q[:, 2:], xy, atol=1e-6)


def test_p3p_finds_the_solutions_of_opencv():
    cv2 = pytest.importorskip("cv2")
    for seed in range(100):
        X = pm.scene_points(np.random.default_rng(seed), 3)
        uv = pm.project(pm.K_CAM, 0 * pm.DIST, pm.T_OBJ, X)
        ours = pm.p3p(X, pm.undistort(pm.K_CAM, 0 * pm.DIST, uv))
        n, rs, ts = cv2.solveP3P(X.reshape(-1, 1, 3), uv.reshape(-1, 1, 2), pm.K_CAM, None, flags=cv2.SOLVEPNP_P3P)
        for r, t in zip(rs[:n], ts[:n]):
            T = make(rot_exp(np.ravel(r)), np.ravel(t))
            Q = X @ T[:3, :3].T + T[:3, 3]
            if (Q[:, 2] > 0).all() and np.abs(pm.project(pm.K_CAM, 0 * pm.DIST, T, X) - uv).max() < 1e-3:
                assert min(sum(pm.pose_error(T, S)) for S in ours) < 0.1


def test_p3p_samples_need_far_fewer_tries():
    tries = {3: [], 6: []}
    for s in tries:
        for seed in range(10):
            rng = np.random.default_rng(seed)
            X = pm.scene_points(rng, 50)
            uv = pm.project(pm.K_CAM, pm.DIST, pm.T_OBJ, X) + rng.normal(0, 0.5, (50, 2))
            uv[:20] = rng.uniform((0, 0), pm.SIZE, (20, 2))
            T, _, k = pm.pnp_ransac(X, pm.undistort(pm.K_CAM, pm.DIST, uv), 2.5 / 764, rng, s=s)
            assert pm.pose_error(T)[1] < 1.5
            tries[s].append(k)
    assert np.median(tries[3]) < 0.4 * np.median(tries[6])


def test_pnp_noise_formula():
    out, radius = [], []
    for seed in range(200):
        rng = np.random.default_rng(seed)
        X = pm.scene_points(rng, 30)
        P = X @ pm.T_OBJ[:3, :3].T + pm.T_OBJ[:3, 3]
        T = pm.refine_pose(pm.T_OBJ, X, P[:, :2] / P[:, 2:] + rng.normal(0, 0.5 / 764, (30, 2)), iters=4)
        out.append(T[:3, 3] - pm.T_OBJ[:3, 3])
        radius.append(math.sqrt(((P - P.mean(0))[:, :2] ** 2).sum(1).mean()))
    side, depth = pm.pnp_sigma(764, pm.T_OBJ[2, 3], np.mean(radius), 30, 0.5)
    assert np.std(out, axis=0) == pytest.approx([side, side, depth], rel=0.2)


def test_keystone_is_the_difference_that_no_shift_can_hide():
    f, side, dist, tilt = 764.0, 0.04, 0.5, 0.2
    X = pm.SQUARE * (side / 0.08)
    def image(angle):
        return pm.project(np.diag([f, f, 1.0]), 0 * pm.DIST, make(rot_exp(np.array([0, angle, 0])), [0, 0, dist]), X)
    d = image(tilt) - image(-tilt)
    assert np.abs(d[:, 1]) == pytest.approx(np.full(4, pm.flip_probability(f, side, dist, tilt, 0.3)[0]), rel=0.01)
    assert d[:, 0] == pytest.approx(np.full(4, d[0, 0]))        # sideways: all corners alike, a translation


def test_fold_radius_is_the_largest_distorted_radius():
    d = np.array([-0.30, 0.0, 0, 0, 0.0])
    r = pm.fold_radius(d)
    assert r == pytest.approx(math.sqrt(1 / 0.9))
    x = np.linspace(0, 2, 2001)
    assert x[np.argmax(pm.distort(np.column_stack([x[:1200], 0 * x[:1200]]), d)[:, 0])] == pytest.approx(r, abs=2e-3)
    assert pm.fold_radius(pm.DIST) == math.inf


def test_board_tilt_decides_how_well_f_is_known():
    sigma = [pm.calibrate(*pm.board_views(np.random.default_rng(3), 10, tilt=t), K0=pm.K_CAM)[4][0] for t in (0.1, 0.6)]
    assert sigma[0] > 5 * sigma[1]


# ---------------------------------------------------------------- visual servoing
def test_mean_interaction_matrix_does_not_retreat():
    for angle in (0.3, 1.0, 2.5):
        c, s = math.cos(angle), math.sin(angle)
        goal = pm.SQUARE[:, :2] / 0.3
        seen = goal @ np.array([[c, -s], [s, c]])
        twist = pm.ibvs_mean(seen, goal, np.full(4, 0.3), np.full(4, 0.3), 0.8)
        assert np.allclose(twist, [0, 0, 0, 0, 0, -2 * 0.8 * math.tan(angle / 2)], atol=1e-12)


def test_wrong_depth_only_scales_the_translation():
    for eta in (0.3, 1.0, 4.0):
        L = np.vstack([pm.interaction(x, y, 0.3) for x, y in pm.SQUARE[:, :2] / 0.3])
        Lh = np.vstack([pm.interaction(x, y, 0.3 * eta) for x, y in pm.SQUARE[:, :2] / 0.3])
        assert np.allclose(np.linalg.pinv(Lh) @ L, np.diag([eta] * 3 + [1] * 3), atol=1e-9)


def test_hybrid_law_makes_its_errors_decay():
    rng = np.random.default_rng(0)
    for _ in range(10):
        T = make(rot_exp(rng.normal(0, 0.4, 3)), rng.normal(0, 0.05, 3))              # current camera in the goal frame
        g = np.array([0.02, -0.01, 0.30])                                             # object centre in the goal frame
        def errors(T):
            c = inv(T)[:3, :3] @ g + inv(T)[:3, 3]
            return np.r_[c[:2] / c[2] - g[:2] / g[2], math.log(c[2] / g[2]), rot_log(T[:3, :3])], c
        e, c = errors(T)
        twist, h = pm.hybrid(T, c[:2] / c[2], g[:2] / g[2], c[2], g[2], 0.8), 1e-6
        e2, _ = errors(T @ make(rot_exp(twist[3:] * h), twist[:3] * h))
        assert np.allclose((e2 - e) / h, -0.8 * e, atol=1e-4)


def test_hybrid_keeps_the_target_in_view():
    corner = make(rot_exp(np.radians([13.0, 50.3, 97.8])), [-0.243, -0.248, -0.363])
    T, log = pm.servo("hybrid", corner, pm.GOAL, pm.SQUARE)
    assert log[:, 0].max() < 0.6 and max(pm.pose_error(T, pm.GOAL)) < 0.05


def test_interaction_matrix_is_the_derivative_of_the_image_point():
    rng = np.random.default_rng(6)
    for _ in range(20):
        P, twist, h = np.append(rng.uniform(-0.1, 0.1, 2), rng.uniform(0.2, 0.6)), rng.normal(size=6), 1e-6
        def seen(s):
            q = inv(make(rot_exp(twist[3:] * s), twist[:3] * s)) @ np.append(P, 1)       # the camera moves, the point stays
            return q[:2] / q[2]
        assert np.allclose((seen(h) - seen(-h)) / (2 * h), pm.interaction(*(P[:2] / P[2]), P[2]) @ twist, atol=1e-5)


def test_both_servo_laws_reach_the_goal():
    start = make(rot_exp(np.array([0.0, 0.5, 0.2])), [-0.20, 0.05, -0.42])
    for kind in ("ibvs", "pbvs"):
        T, log = pm.servo(kind, start, pm.GOAL, pm.SQUARE)
        assert max(pm.pose_error(T, pm.GOAL)) < 0.05
        assert log[-1, 1] < 0.1


def test_pbvs_loses_the_target_and_ibvs_retreats():
    corner = make(rot_exp(np.radians([13.0, 50.3, 97.8])), [-0.243, -0.248, -0.363])
    assert pm.servo("pbvs", corner, pm.GOAL, pm.SQUARE)[1][:, 0].max() > 1.0             # a corner leaves the image
    assert pm.servo("ibvs", corner, pm.GOAL, pm.SQUARE)[1][:, 0].max() < 1.0
    turned = make(rot_exp(np.array([0, 0, math.pi - 1e-6])), [0, 0, -0.30])
    assert pm.servo("ibvs", turned, pm.GOAL, pm.SQUARE)[1][:, 2].max() > 1.0             # runs away by metres
    assert pm.servo("pbvs", turned, pm.GOAL, pm.SQUARE)[1][:, 2].max() < 1e-3


def test_retreat_speed_for_a_turn_about_the_optical_axis():
    for angle in (0.3, 2.0, 3.1):
        c, s, Z = math.cos(angle), math.sin(angle), 0.3
        goal = pm.SQUARE[:, :2] / Z
        seen = goal @ np.array([[c, -s], [s, c]])               # the camera is turned by +angle
        assert np.allclose(pm.ibvs(seen, goal, np.full(4, Z), 0.8), [0, 0, -0.8 * Z * (1 - c), 0, 0, -0.8 * s], atol=1e-12)


def test_three_points_are_singular_on_their_cylinder():
    ring = 0.05 * np.array([[math.cos(a), math.sin(a), 0] for a in (0.3, 2.0, 4.0)])
    def cond(f, pts):
        P = pts - np.array([f * 0.05 * math.cos(5.2), f * 0.05 * math.sin(5.2), -0.3])
        return np.linalg.cond(np.vstack([pm.interaction(p[0] / p[2], p[1] / p[2], p[2]) for p in P]))
    assert cond(1.0, ring) > 1e12 and cond(0.6, ring) < 1e4
    assert cond(1.0, np.vstack([ring, [0, 0, 0]])) < 1e3        # a fourth point removes the singularity


def test_flat_target_has_a_second_solution():
    T = make(rot_exp(np.array([math.pi, 0, 0])) @ rot_exp(np.array([0, 0.2, 0])), [0.02, 0.0, 0.5])
    F = pm.flipped(T)
    v = T[:3, 3] / np.linalg.norm(T[:3, 3])
    assert F[:3, 2] @ v == pytest.approx(T[:3, 2] @ v) and pm.pose_error(F, T)[0] > 10
    xy = pm.project(np.eye(3), 0 * pm.DIST, T, pm.SQUARE / 2)
    E = pm.refine_pose(F, pm.SQUARE / 2, xy)                    # stays near the wrong tilt: a local minimum
    assert pm.pose_error(E, T)[0] > 10


def test_wrong_focal_length_moves_the_pbvs_goal_only():
    start = make(rot_exp(np.array([0.0, 0.5, 0.2])), [-0.20, 0.05, -0.42])
    assert pm.servo("ibvs", start, pm.GOAL, pm.SQUARE, f_scale=1.05)[1][-1, 2] < 1e-4
    assert pm.servo("pbvs", start, pm.GOAL, pm.SQUARE, f_scale=1.05)[1][-1, 2] == pytest.approx(0.0143, abs=1e-3)


# ---------------------------------------------------------------- depth to pose, filter
def test_depth_pose_of_a_box():
    T = make(rot_exp(np.array([2.7, 0.2, 0.3])), [0.02, -0.01, 0.35])
    for seed in range(5):
        mask, depth, K = pm.synthetic_box(np.random.default_rng(seed), T)
        est = pm.depth_pose(mask, depth, K, previous=T)
        deg, mm = pm.pose_error(est, T)
        assert deg < 5 and mm < 3
        assert np.linalg.det(est[:3, :3]) == pytest.approx(1)


def test_filter_rejects_flips_and_follows_a_real_move():
    f = pm.PoseFilter(math.radians(2.0), 0.004)
    errors, accepted = [], []
    for t, T, truth in pm.pose_stream(np.random.default_rng(7), flip=0.1, wild=0.05):
        est, ok = f.update(T, t)
        if t > 1:
            errors.append(pm.pose_error(est, truth))
            accepted.append((ok, pm.pose_error(T, truth)[0] > 60))
    assert max(e[0] for e in errors) < 5 and max(e[1] for e in errors) < 12
    assert not any(ok for ok, wrong in accepted if wrong)
    f = pm.PoseFilter(math.radians(2.0), 0.004)
    for t, T, truth in pm.pose_stream(np.random.default_rng(8), flip=0, wild=0, move_at=150):
        est, _ = f.update(T, t)
    assert pm.pose_error(est, truth)[1] < 8


# ---------------------------------------------------------------- micro-ROS link
def test_symmetric_objects_have_no_flips():
    rng = np.random.default_rng(1)
    for folds in (2, 4):
        R = rot_exp(rng.normal(size=3))
        S = R @ rot_exp(np.array([0, 0, 2 * math.pi / folds]))
        assert np.linalg.norm(rot_log(S @ R.T)) > 1.5
        assert np.linalg.norm(pm.symmetric_residual(S, R, [0, 0, 1], folds)) < 1e-9
    R, tilt = rot_exp(rng.normal(size=3)), rot_exp(np.array([0.1, 0, 0]))
    e = pm.symmetric_residual(R @ tilt @ rot_exp(np.array([0, 0, 2.0])), R, [0, 0, 1])
    assert np.linalg.norm(e) == pytest.approx(0.1)              # only the tilt of the axis is left
    assert abs(e @ (R @ [0, 0, 1])) < 1e-12


def test_velocity_state_removes_the_lag():
    dt, v, lag = 1 / 30, 0.1, []
    mp = pm.MovingPoint(0.004, 0.02 ** 2, np.zeros(3), 0.0)
    for i in range(1, 300):
        lag.append(mp.update(np.array([v * i * dt, 0, 0]), i * dt)[0] - v * i * dt)
    assert abs(lag[-1]) < 1e-5 and mp.ahead(0.06)[0] == pytest.approx(v * 299 * dt + 0.006, abs=1e-5)


# ---------------------------------------------------------------- clock, serial link, encoder
def test_smallest_round_trip_bounds_the_offset_error():
    rng = np.random.default_rng(2)
    for _ in range(200):
        s = np.array([pm.wifi_exchange(rng, 0.1 * i, lambda t: 0.5) for i in range(8)])
        off, rtt, _ = pm.clock_offset(s)
        assert abs(off - 0.5) <= (rtt - 2e-3) / 2 + 1e-12       # 1 ms each way is the fastest possible trip


def test_clock_model_learns_the_drift():
    model = pm.ClockModel()
    for n in range(8):
        model.add(0.2 + 40e-6 * 10 * n, 4e-3, 10.0 * n)
    assert model.offset(80.0) == pytest.approx(0.2 + 40e-6 * 80, abs=1e-9)


def test_crc_generator_detects_two_bit_errors_in_every_frame():
    assert pm.crc_period() == 32767                             # x^15 + x + 1 is primitive
    rng = np.random.default_rng(3)
    data = rng.integers(0, 256, 512, dtype=np.uint8)
    good = pm.crc16(data.tobytes())
    for k in range(300):                                        # two wrong bits, odd number of bits, burst up to 16 bits
        bits = np.unpackbits(data, bitorder="little")
        if k % 3 == 0:
            hit = rng.choice(4096, 2, replace=False)
        elif k % 3 == 1:
            hit = rng.choice(4096, 2 * rng.integers(1, 6) + 1, replace=False)
        else:
            a = rng.integers(0, 4080)
            hit = a + np.r_[0, 1 + np.flatnonzero(rng.random(15) < 0.5)]
        bits[hit] ^= 1
        assert pm.crc16(np.packbits(bits, bitorder="little").tobytes()) != good


def test_crc_check_value_and_frame_layout():
    assert pm.crc16(b"123456789") == 0xBB3D                     # published check value of CRC-16/ARC
    assert pm.frame(bytes([0x80, 0, 0x7E, 0x7D])).hex() == "7e810004008000" + "7d5e7d5d" + "c841"


def test_deframer_round_trip_in_any_chunks():
    rng = np.random.default_rng(9)
    payloads = [bytes(rng.choice([0x7E, 0x7D, 0x5E, 0, 255], rng.integers(1, 80)).astype(np.uint8)) for _ in range(50)]
    wire = b"".join(pm.frame(p) for p in payloads)
    rx, out, k = pm.Deframer(), [], 0
    while k < len(wire):
        n = int(rng.integers(1, 20))
        out += rx.feed(wire[k:k + n])
        k += n
    assert out == payloads and rx.dropped == 0


def test_one_damaged_or_lost_byte_costs_one_frame():
    payloads = [bytes([k] * 20) for k in range(1, 6)]
    frames = [bytearray(pm.frame(p)) for p in payloads]
    damaged = [bytes(f) for f in frames]
    damaged[2] = bytes(frames[2][:9]) + bytes([frames[2][9] ^ 4]) + bytes(frames[2][10:])
    assert pm.Deframer().feed(b"".join(damaged)) == payloads[:2] + payloads[3:]
    damaged[2] = bytes(frames[2][:9] + frames[2][10:])
    assert pm.Deframer().feed(b"".join(damaged)) == payloads[:2] + payloads[3:]


def test_packets_match_the_client_limits():
    assert pm.packets(504)[0] == 1 and pm.packets(505)[0] == 2                          # 4 + 8 + 500 = 512 bytes
    assert [pm.packets(pm.CDR[k])[0] for k in ("Odometry", "JointState", "LaserScan 360")] == [2, 1, 6]


def test_edges_are_lost_only_when_interrupts_stay_masked_longer_than_an_edge():
    rng = np.random.default_rng(10)
    assert pm.count_edges(20000, 500e-6, 0.01, 400e-6, rng) == 0
    assert pm.count_edges(20000, 500e-6, 0.01, 3e-3, rng) > 0.005
    assert pm.count_edges(20000, 5e-6, 0.001, 100e-6, rng, latched=1e9) == 0            # a hardware counter
