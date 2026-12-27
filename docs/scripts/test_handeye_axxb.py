"""Tests of handeye_axxb.py (lesson 21.3, AX = XB).

    python3 -m pytest -q docs/scripts/test_handeye_axxb.py
The comparison with OpenCV is skipped when cv2 is missing.
"""
import math

import numpy as np
import pytest

import handeye_axxb as he

SOLVERS = [he.tsai_lenz, he.park_martin]


def random_pose(rng, angle=3.0):
    return he.make(he.rot_exp(rng.uniform(-1, 1, 3) * angle / math.sqrt(3)), rng.uniform(-1, 1, 3))


def test_exp_and_log_are_inverse_also_near_zero_and_pi():
    rng = np.random.default_rng(0)
    for a in (1e-12, 1e-6, 0.3, 2.0, math.pi - 1e-3, math.pi - 1e-7):
        for _ in range(20):
            w = rng.normal(size=3)
            w *= a / np.linalg.norm(w)
            R, back = he.rot_exp(w), he.rot_log(he.rot_exp(w))
            assert np.allclose(R.T @ R, np.eye(3), atol=1e-12)
            assert np.allclose(he.rot_exp(back), R, atol=1e-6)
            if a < math.pi - 1e-4:                              # at pi both w and -w are correct
                assert np.allclose(back, w, atol=1e-6)


def test_every_pair_satisfies_ax_equals_xb():
    rng = np.random.default_rng(1)
    G, C = he.observe(rng, he.stations(rng, 6), 0, 0)
    pairs = he.motion_pairs(G, C)
    assert len(pairs) == 15
    for A, B in pairs:
        assert np.allclose(A @ he.X_TRUE, he.X_TRUE @ B, atol=1e-12)
        alpha, beta = he.rot_log(A[:3, :3]), he.rot_log(B[:3, :3])
        assert np.allclose(alpha, he.X_TRUE[:3, :3] @ beta, atol=1e-9)                  # the axes are rotated by R_X
        assert np.linalg.norm(alpha) == pytest.approx(np.linalg.norm(beta))             # the angles are equal


@pytest.mark.parametrize("solver", SOLVERS)
def test_exact_without_noise(solver):
    rng = np.random.default_rng(2)
    for _ in range(20):
        X, Y = random_pose(rng), random_pose(rng)
        G = [random_pose(rng, 1.5) for _ in range(5)]
        C = [he.inv(X) @ he.inv(g) @ Y for g in G]
        assert np.allclose(solver(he.motion_pairs(G, C)), X, atol=1e-8)


def test_two_motions_from_the_worked_example():
    X = he.make(he.rot_exp(np.array([0, 0, math.pi / 2])), [0.05, 0, 0.03])
    pairs = []
    for w, t in (([math.pi / 2, 0, 0], [0, 0, 0.1]), ([0, math.pi / 2, 0], [0.1, 0, 0])):
        A = he.make(he.rot_exp(np.array(w)), t)
        pairs.append((A, he.inv(X) @ A @ X))
    assert np.allclose(np.degrees(he.rot_log(pairs[0][1][:3, :3])), [0, -90, 0])
    assert np.allclose(pairs[0][1][:3, 3], [-0.03, 0, 0.07])
    for solver in SOLVERS:
        assert np.allclose(solver(pairs), X, atol=1e-12)


@pytest.mark.parametrize("solver", SOLVERS)
def test_error_with_noise_and_more_stations_help(solver):
    def median(n):
        errors = []
        for seed in range(12):
            rng = np.random.default_rng(seed)
            G, C = he.observe(rng, he.stations(rng, n), *he.NOISE)
            errors.append(he.error(solver(he.motion_pairs(G, C))))
        return np.median(errors, axis=0)
    few, many = median(4), median(20)
    assert many[0] < 0.35 and many[1] < 2.5
    assert (many < few).all()


def test_refinement_is_better_and_knows_its_accuracy():
    closed, joint, z, chi = [], [], [], []
    for seed in range(12):
        rng = np.random.default_rng(seed)
        G, C = he.observe(rng, he.stations(rng, 8), *he.NOISE)
        X0 = he.park_martin(he.motion_pairs(G, C))
        X, _, cov, chi2 = he.refine(G, C, X0, *he.NOISE)
        closed.append(he.error(X0)[1])
        joint.append(he.error(X)[1])
        z.append(joint[-1] / (1e3 * math.sqrt(np.trace(cov[3:6, 3:6]))))
        chi.append(chi2)
    assert np.median(joint) < np.median(closed)
    assert 0.5 < np.median(z) < 1.5
    assert 0.7 < np.mean(chi) < 1.3


def test_wrong_arm_poses_raise_chi_square():
    rng = np.random.default_rng(3)
    G, C = he.observe(rng, he.stations(rng, 10), *he.NOISE, (math.radians(0.5), 0.002))
    X0 = he.park_martin(he.motion_pairs(G, C))
    assert he.refine(G, C, X0, *he.NOISE)[3] > 3


def test_parallel_axes_leave_one_direction_free():
    rng = np.random.default_rng(4)
    axis = np.array([1.0, 0, 0])                                # rotation axis in the camera frame
    G, C = he.observe(rng, he.stations(rng, 8, axis=axis), 0, 0)
    pairs = he.motion_pairs(G, C)
    assert max(he.excitation(pairs)) < 1e-6
    a = he.X_TRUE[:3, :3] @ axis                                # the same axis in the flange frame
    slid = he.make(he.X_TRUE[:3, :3], he.X_TRUE[:3, 3] + 0.02 * a)
    assert max(np.abs(A @ slid - slid @ B).max() for A, B in pairs) < 1e-12
    turned = he.make(he.rot_exp(0.3 * a) @ he.X_TRUE[:3, :3], he.X_TRUE[:3, 3])
    assert max(np.abs((A @ turned - turned @ B)[:3, :3]).max() for A, B in pairs) < 1e-12
    assert max(np.abs((A @ turned - turned @ B)[:3, 3]).max() for A, B in pairs) > 0.01


def test_translation_only_gives_no_translation_of_x():
    rng = np.random.default_rng(5)
    G, C = he.observe(rng, he.stations(rng, 6, spread=0.0), 0, 0)
    assert max(he.excitation(he.motion_pairs(G, C))) < 1e-6
    good = he.excitation(he.motion_pairs(*he.observe(rng, he.stations(rng, 6), 0, 0)))
    assert min(good) > 0.2


def test_eye_to_hand_uses_inverted_arm_poses():
    rng = np.random.default_rng(6)
    T_bc, T_gt = random_pose(rng), random_pose(rng)
    G = [random_pose(rng, 1.2) for _ in range(6)]
    C = [he.inv(T_bc) @ g @ T_gt for g in G]
    assert np.allclose(he.park_martin(he.motion_pairs([he.inv(g) for g in G], C)), T_bc, atol=1e-9)
    assert not np.allclose(he.park_martin(he.motion_pairs(G, C)), T_bc, atol=1e-2)


def test_noise_gain_formula():
    theta, phi, sigma = math.radians(40), math.radians(50), 1e-3
    N = [he.rot_exp(theta * np.array(a)) - np.eye(3) for a in ([1.0, 0, 0], [math.cos(phi), math.sin(phi), 0])]
    C = np.vstack(N)                                            # t_X = pinv(C) d, noise sigma on every row of d
    exact = math.sqrt(np.trace(np.linalg.inv(C.T @ C)))
    assert he.noise_gain(theta, phi) == pytest.approx(exact, rel=1e-12)
    out = []
    for seed in range(300):
        rng, pairs = np.random.default_rng(seed), []
        for R in N:
            A = he.make(R + np.eye(3), np.zeros(3))
            pairs.append((A, he.inv(he.X_TRUE) @ A @ he.X_TRUE @ he.make(he.rot_exp(rng.normal(0, sigma, 3)), np.zeros(3))))
        out.append(he.rot_log(he.X_TRUE[:3, :3].T @ he.park_martin(pairs)[:3, :3]))
    assert math.sqrt((np.array(out) ** 2).sum(1).mean()) / sigma == pytest.approx(exact, rel=0.1)


def test_screw_invariants_need_no_x():
    rng = np.random.default_rng(7)
    for _ in range(20):
        A, X = random_pose(rng), random_pose(rng)
        assert np.abs(he.screw_mismatch([(A, he.inv(X) @ A @ X)])).max() < 1e-9


def test_bad_stations_are_found_and_good_ones_kept():
    kept = 0
    for seed in range(8):
        rng = np.random.default_rng(seed)
        G, C = he.observe(rng, he.stations(rng, 12), *he.NOISE)
        kept += len(he.drop_bad_stations(G, C, *he.NOISE))
        G[4] = G[4] @ he.make(he.rot_exp(np.array([math.radians(6), 0, 0])), [0.01, 0, 0])
        assert 4 not in he.drop_bad_stations(G, C, *he.NOISE)
    assert kept >= 8 * 12 - 2


def test_against_opencv():
    cv2 = pytest.importorskip("cv2")
    for seed in range(10):
        rng = np.random.default_rng(seed)
        G, C = he.observe(rng, he.stations(rng, 10), *he.NOISE)
        args = [[T[:3, :3] for T in G], [T[:3, 3] for T in G], [T[:3, :3] for T in C], [T[:3, 3] for T in C]]
        pairs = he.motion_pairs(G, C)
        park = cv2.calibrateHandEye(*args, method=cv2.CALIB_HAND_EYE_PARK)
        assert max(he.error(he.park_martin(pairs), he.make(park[0], park[1].ravel()))) < 1e-6
        tsai = cv2.calibrateHandEye(*args, method=cv2.CALIB_HAND_EYE_TSAI)
        deg, mm = he.error(he.tsai_lenz(pairs), he.make(tsai[0], tsai[1].ravel()))
        assert deg < 0.1 and mm < 0.6                           # OpenCV weights the pairs differently
