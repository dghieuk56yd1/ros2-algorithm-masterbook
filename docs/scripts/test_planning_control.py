"""Tests of planning_control.py (chapters 15 and 16): python3 -m pytest -q docs/scripts/test_planning_control.py

The Dubins comparison needs the `ompl` package and is skipped without it.
"""
import math

import numpy as np
import pytest

import planning_control as pc


@pytest.fixture(scope="module")
def scene():
    return pc.hybrid_scene()


def random_map(rng, density=0.25, shape=(24, 30)):
    blocked = rng.random(shape) < density
    blocked[2, 2] = blocked[-3, -3] = False
    return blocked


def test_radii_of_the_padded_footprint():
    r_in, r_out = pc.footprint_radii(pc.FOOTPRINT)
    assert r_in == pytest.approx(0.075) and r_out == pytest.approx(math.hypot(0.255, 0.13))


def test_inflation_values_seen_in_nav2():
    """Costs across corridors as printed by a real planner_server (Humble) with nav2_params.yaml of repo A."""
    r_in, _ = pc.footprint_radii(pc.FOOTPRINT)
    seen = {2: [254, 253, 253, 254], 3: [254, 253, 196, 253, 254], 5: [254, 253, 196, 119, 196, 253, 254],
            6: [254, 253, 196, 119, 119, 196, 253, 254]}
    for cells, want in seen.items():
        occ = np.ones((30, 30), bool)
        occ[10:10 + cells] = False
        cost, _ = pc.inflate(occ, pc.RES, r_in, 0.13, 10.0)
        assert cost[9:11 + cells, 15].tolist() == want


def test_grid_planner_accepts_a_corridor_the_robot_does_not_fit():
    r_in, _ = pc.footprint_radii(pc.FOOTPRINT)
    occ = np.ones((40, 60), bool)
    occ[20:23] = False                                          # 0.15 m wide, the padded robot is 0.26 m wide
    cost, _ = pc.inflate(occ, pc.RES, r_in, 0.13, 10.0)
    assert pc.grid_search(cost, (21, 8), (21, 50))[0] is not None
    assert not pc.FootprintChecker(occ, pc.RES).free((1.5, 21.5 * pc.RES, 0.0))[0]


def test_octile_is_consistent(rng=np.random.default_rng(0)):
    for a, b, goal in rng.integers(0, 40, (300, 3, 2)):
        d = pc.octile(a, b)
        assert pc.octile(a, goal) <= d + pc.octile(b, goal) + 1e-9


def test_astar_matches_dijkstra_and_weight_bounds_the_cost():
    for seed in range(20):
        rng = np.random.default_rng(seed)
        blocked = random_map(rng)
        cost = np.where(blocked, pc.INSCRIBED, rng.integers(0, 200, blocked.shape))
        s, g = (2, 2), (21, 27)
        best = pc.grid_search(cost, s, g, 0.0)
        if best[0] is None:
            assert pc.grid_search(cost, s, g, 1.0)[0] is None
            continue
        astar = pc.grid_search(cost, s, g, 1.0)
        assert astar[1] == pytest.approx(best[1]) and astar[2] <= best[2]
        for w in (1.5, 3.0):
            assert pc.grid_search(cost, s, g, w)[1] <= w * best[1] + 1e-9


def test_inconsistent_heuristic_needs_reopening():
    edges = {"S": {"A": 3.0, "B": 1.0}, "B": {"A": 1.0}, "A": {"G": 3.0}, "G": {}}
    h = {"S": 5, "A": 0, "B": 4, "G": 0}                        # admissible: true costs are 5, 3, 4, 0
    assert pc.small_astar(edges, h, "S", "G", reopen=False)[0] == 6
    assert pc.small_astar(edges, h, "S", "G", reopen=True)[0] == 5


def test_theta_star_is_between_euclid_and_astar():
    for seed in range(15):
        blocked = random_map(np.random.default_rng(100 + seed), 0.15)
        s, g = (2, 2), (21, 27)
        grid = pc.grid_search(np.where(blocked, pc.INSCRIBED, 0), s, g)
        path, length, _ = pc.theta_star(blocked, s, g)
        if grid[0] is None:
            continue
        assert math.hypot(19, 25) - 1e-9 <= length <= grid[1] + 1e-9
        for a, b in zip(path, path[1:]):                        # neighbours may squeeze past a corner, as in A*
            assert pc.line_free(blocked, a, b) or max(abs(a[0] - b[0]), abs(a[1] - b[1])) == 1


def test_dstar_lite_equals_astar_after_every_change():
    for seed in range(12):
        rng = np.random.default_rng(seed)
        blocked = random_map(rng, 0.2)
        s, g = (2, 2), (21, 27)
        ds = pc.DStarLite(blocked, s, g)
        path, c = ds.plan()
        for _ in range(6):
            ref = pc.grid_search(np.where(blocked, pc.INSCRIBED, 0), s, g)[1]
            assert c == ref == math.inf or c == pytest.approx(ref)
            if path is None:
                break
            s = path[min(2, len(path) - 1)]
            changed = {}
            for cell in map(tuple, rng.integers(0, (24, 30), (15, 2))):
                if cell not in (s, g):
                    blocked[cell] = changed[cell] = not blocked[cell]
            ds.move_and_change(s, changed)
            path, c = ds.plan()


def test_dubins_reaches_the_goal_and_is_not_shorter_than_the_line():
    rng = np.random.default_rng(1)
    for _ in range(300):
        a, b = rng.uniform([-2, -2, -np.pi], [2, 2, np.pi], (2, 3))
        length, pts = pc.dubins_path(a, b, 0.5)
        assert np.allclose(pts[-1, :2], b[:2], atol=1e-7) and abs(pc.wrap(pts[-1, 2] - b[2])) < 1e-7
        assert length >= np.linalg.norm(a[:2] - b[:2]) - 1e-9


def test_dubins_length_matches_ompl():
    ob = pytest.importorskip("ompl.base")
    try:
        space = ob.DubinsStateSpace(0.5)
        state = space.allocState
    except (AttributeError, TypeError):
        pytest.skip("this build of ompl has no Dubins space")
    rng = np.random.default_rng(2)
    for _ in range(300):
        q = rng.uniform([-2, -2, -np.pi], [2, 2, np.pi], (2, 3))
        states = []
        for x, y, th in q:
            s = state()
            s.setX(x)
            s.setY(y)
            s.setYaw(th)
            states.append(s)
        assert pc.dubins(*q, 0.5)[0] == pytest.approx(space.distance(*states), abs=1e-6)


def test_hybrid_path_is_drivable_and_free(scene):
    occ, cost, _, checker = scene
    s, g = (0.6, 0.6, 0.0), (5.4, 3.0, math.pi / 2)
    path, c, n, shot = pc.hybrid_astar(cost, checker, s, g, 0.5)
    assert np.allclose(path[0], s) and np.allclose(path[-1, :2], g[:2]) and abs(pc.wrap(path[-1, 2] - g[2])) < 1e-6
    assert checker.free(path).all() and pc.max_curvature(path) < 2.0 + 1e-3
    step = np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1)
    assert step.max() < 0.06                                    # no gap between the pieces
    grid = pc.grid_search(cost, pc.cell_of(*s[:2]), pc.cell_of(*g[:2]))[0]
    assert pc.max_curvature(pc.with_heading(pc.to_metres(grid))) > 10


def test_informed_samples_fill_the_ellipse():
    rng = np.random.default_rng(3)
    s, g, c = np.array([1.0, 1.0]), np.array([4.0, 3.0]), 4.5
    p = np.array([pc.sample_informed(rng, s, g, c) for _ in range(20000)])
    total = np.linalg.norm(p - s, axis=1) + np.linalg.norm(p - g, axis=1)
    assert total.max() <= c + 1e-9
    a, b = c / 2, math.sqrt(c * c - ((g - s) ** 2).sum()) / 2    # uniform ellipse: variance a^2/4, b^2/4
    var = np.linalg.eigvalsh(np.cov(p.T))
    assert np.allclose(var, sorted([a * a / 4, b * b / 4]), rtol=0.05)


def test_rrt_star_improves_and_stays_above_the_optimum():
    world, s, g = pc.rrt_world()
    best = pc.visibility_optimum(world, s, g)
    star, path = pc.rrt(world, s, g, 1500, seed=1)
    plain, _ = pc.rrt(world, s, g, 1500, star=False, seed=1)
    assert best <= star[-1] < plain[-1]
    assert all(world.free(a, b) for a, b in zip(path, path[1:])) and pc.path_length(path) == pytest.approx(star[-1])
    assert (np.diff(star[np.isfinite(star)]) <= 1e-9).all()


def test_rrt_connect_and_shortcut():
    world, s, g = pc.rrt_world()
    for seed in range(5):
        path, _ = pc.rrt_connect(world, s, g, seed=seed)
        assert np.allclose(path[0], s) and np.allclose(path[-1], g)
        short = pc.shortcut(world, path, seed=seed)
        assert all(world.free(a, b) for a, b in zip(short, short[1:]))
        assert pc.path_length(short) <= pc.path_length(path) + 1e-9


def test_pursuit_arc_passes_through_the_carrot():
    p = np.array([0.32, 0.24])
    v, w = pc.pure_pursuit(np.array([[0.0, 0.0], p * 2]), 0.2, dict(lookahead=0.4, v_max=0.2))
    kappa = w / v
    assert kappa == pytest.approx(3.0)
    centre = np.array([0.0, 1 / kappa])
    assert np.linalg.norm(p - centre) == pytest.approx(1 / kappa)


def test_regulation_rules():
    cfg = dict(pc.RPP_A)
    line = np.column_stack([np.linspace(0, 3, 100), np.zeros(100)])
    assert pc.regulated_pure_pursuit(line, 0.2, cfg) == pytest.approx((0.2, 0.0))
    y = 0.05                                                    # carrot 0.3 m away: radius 0.9 m, no slowing yet
    bend = np.array([[0, 0], [math.sqrt(0.09 - y * y), y], [3.0, 3.0]])
    assert pc.regulated_pure_pursuit(bend, 0.2, cfg)[0] == pytest.approx(0.2)
    y = 0.09 / (2 * 0.6)                                        # radius 0.6 m: 0.2 * 0.6 / 0.9
    bend = np.array([[0, 0], [math.sqrt(0.09 - y * y), y], [3.0, 3.0]])
    v, w = pc.regulated_pure_pursuit(bend, 0.2, cfg)
    assert v == pytest.approx(0.2 * 0.6 / 0.9) and w == pytest.approx(v / 0.6)
    near = dict(cfg, cost_scaling=True, inflation_scaling=10.0, inscribed=0.075, cost_dist=0.3, cost_gain=1.0)
    cost = 252 * math.exp(-10 * (0.2 - 0.075))
    assert pc.regulated_pure_pursuit(line, 0.2, near, cost)[0] == pytest.approx(0.2 * 0.2 / 0.3)
    assert pc.regulated_pure_pursuit(line[:5], 0.2, cfg)[0] < 0.1       # 0.12 m left: approach scaling


def test_delay_limit_of_pure_pursuit():
    assert pc.delayed_pursuit(1.8) > 0.05 and pc.delayed_pursuit(2.1) < 1e-3


def test_rpp_beats_pure_pursuit_at_a_sharp_corner():
    worst = {}
    for name, ctrl in (("pp", pc.pure_pursuit), ("rpp", pc.regulated_pure_pursuit)):
        log, _ = pc.track(pc.l_path(), ctrl, pc.RPP_A, (0, 0, 0))
        worst[name] = log[:, 5].max()
        assert np.linalg.norm(log[-1, :2] - [2, 2]) < 0.16
        assert np.abs(log[:, 4]).max() <= 0.4 + 1e-9
    assert worst["rpp"] < 0.6 * worst["pp"]


def test_local_controllers_pass_the_post():
    for kind in ("dwa", "mppi"):
        log, t, _ = pc.drive_local(kind)
        assert math.hypot(log[-1, 0] - 4.0, log[-1, 1]) < 0.16 and log[:, 5].min() > 0 and t < 20
    stuck, _, _ = pc.drive_local("dwa", weights=(1.0, 0.8, 0.15))
    assert stuck[-1, 0] < 1.9 and stuck[:, 5].min() > 0


def test_teb_side_depends_on_the_guess():
    _, clearance = pc.local_scene()
    lim = dict(v=0.30, w=1.0, av=0.8, aw=2.0, dv=1.0, dw=2.5)
    x = np.linspace(0, 4, 18)[1:-1]
    for side in (1, -1):
        guess = np.column_stack([x, side * 0.1 * np.sin(np.pi * x / 4), 0 * x])
        poses, dt, _ = pc.teb(np.zeros(3), np.array([4.0, 0, 0]), guess, clearance, lim)
        fine = pc.densify(poses)
        assert side * (fine[np.abs(fine[:, 0] - 2).argmin(), 1] - 0.05) > 0.28
        assert (clearance(fine[:, 0], fine[:, 1]) > 0.18).all() and (dt > 0).all()
        speed = np.linalg.norm(np.diff(poses[:, :2], axis=0), axis=1) / dt
        assert 0.30 < speed.max() < 0.36                        # limits are penalties: the band exceeds them a little


def test_voxel_aging_rules():
    assert pc.voxel_lifetime(15.0, in_view=False) == pytest.approx(15.2)
    assert pc.voxel_lifetime(15.0, 15.0) < 1.1
    assert pc.voxel_lifetime(15.0, 0.0, "exponential") == math.inf           # decay * exp(-t) never becomes negative


def test_informed_volume_and_ball():
    assert [pc.ball_volume(d) for d in (1, 2, 3)] == pytest.approx([2, math.pi, 4 * math.pi / 3])
    assert pc.informed_volume(2.977, 2.4, 2) == pytest.approx(4.12, abs=0.01)
    rng, d, c, m = np.random.default_rng(0), 4, 1.3, 1.0         # Monte Carlo in the bounding box
    half = np.r_[c / 2, np.full(d - 1, math.sqrt(c * c - m * m) / 2)]
    x = rng.uniform(-1, 1, (200000, d)) * half
    f = np.eye(d)[0] * m / 2
    inside = np.linalg.norm(x - f, axis=1) + np.linalg.norm(x + f, axis=1) <= c
    assert inside.mean() * np.prod(2 * half) == pytest.approx(pc.informed_volume(c, m, d), rel=0.02)


def test_completeness_bound_is_safe():
    m, p, n = pc.completeness_samples(8.0, 0.2, 0.3, 24.0)
    hits = np.random.default_rng(0).binomial(n, p, 20000)
    assert m == 200 and np.mean(hits < m) == pytest.approx(0.01, abs=0.004)


def test_softmin_is_a_preconditioned_gradient_step():
    g, std = np.array([0.5, -0.2, 0.1]), np.array([0.4, 0.2, 0.3])
    shift, share = pc.linear_softmin(g, std, 0.3)
    e = np.random.default_rng(1).normal(size=(400000, 3)) * std
    w = np.exp(-(e @ g) / 0.3)
    assert (w @ e) / w.sum() == pytest.approx(shift, abs=0.01)
    assert w.sum() ** 2 / (w ** 2).sum() / len(w) == pytest.approx(share, rel=0.02)


def test_swept_angle_tells_the_sides_apart():
    x = np.linspace(0, 4, 50)
    left, right = (np.column_stack([x, side * np.sin(np.pi * x / 4)]) for side in (1, -1))
    assert pc.swept_angle(right, (2, 0)) - pc.swept_angle(left, (2, 0)) == pytest.approx(2 * math.pi)
    assert pc.swept_angle(left, (2, 3)) == pytest.approx(pc.swept_angle(right, (2, 3)))
