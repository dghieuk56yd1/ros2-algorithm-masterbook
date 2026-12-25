"""Tests for repo_b_fleet_lab.py. The part that runs the repo needs _references/, mujoco and pyyaml."""
import math

import numpy as np
import pytest

import repo_b_fleet_lab as b


def need_repo():
    if not b.REPO.exists():
        pytest.skip("needs _references/sorting-robot-sim")
    pytest.importorskip("mujoco")
    pytest.importorskip("yaml")


def test_allowed_offsets_agree_with_the_overlap_test():
    for turning in (1, 2):
        gap = b.slack(0.8, turning=turning)
        angles = np.radians(np.arange(0, 90, 1.0))
        others = angles if turning == 2 else [0.0]
        def hits(off):
            return any(b.overlap((off, 0), u, (0.8, 0), v) for u in angles for v in others)
        assert hits(gap + 1e-3) and not hits(gap - 1e-3)
    assert b.slack(0.8) == pytest.approx(0.172, abs=5e-4)


def test_motion_times_against_integration():
    for dist in (0.8, 1.6, 2.4, 8.0):
        x = v = t = 0.0
        while x < dist - 1e-5 and t < 20:
            goal = min(1.2, math.sqrt(2 * 0.8 * (dist - x)))
            v = min(goal, v + 0.8 * 1e-4)
            x, t = x + v * 1e-4, t + 1e-4
        assert b.straight_time(dist) == pytest.approx(t, abs=0.02)
    e, t = math.pi / 2, 0.0
    while e > math.radians(2):
        e, t = e - min(2.0, 3 * e) * 1e-4, t + 1e-4
    assert b.turn_time(math.pi / 2, math.radians(2)) == pytest.approx(t, abs=1e-3)


def test_tray_lever_is_the_moment_arm():
    y, z = b.HINGE[0] + b.ARM - b.BASE[0], b.HINGE[1] + b.OFF - b.BASE[1]
    n = np.array([y, z]) / math.hypot(y, z)                   # direction of the rod, tray level
    r = np.array([b.ARM, b.OFF])                              # hinge -> rod pin
    assert b.lever(0.0) == pytest.approx(r[0] * n[1] - r[1] * n[0], abs=1e-6)
    assert b.lever(0.0) == pytest.approx(0.1589, abs=1e-4)
    assert b.payload_limit() == pytest.approx(14.7, abs=0.1)


def test_the_cylinder_lifts_14_but_not_16_kg():
    need_repo()
    assert b.tip(14) > 35 and b.tip(16) < 1


def test_turn_aware_heuristic_is_exact_and_cheaper():
    need_repo()
    out = b.planner_bench(40)
    n0, c0, _ = out["base"]
    n1, c1, _ = out["turns"]
    assert (c1 <= c0).all() and c1.mean() < c0.mean()
    assert n1.mean() * 10 < n0.mean()


def test_heuristic_equals_the_cost_of_the_plan():
    need_repo()
    import sys
    sys.path.insert(0, str(b.REPO))
    from sim import load_map, traffic
    from sim.grid import GridMap
    gm = load_map()
    grid = GridMap(gm)
    cls, _ = b.variant_classes(("turns",))
    t = cls(gm, grid)
    for k in range(6):
        start, goal = tuple(gm["pickups"][k]["cell"]), tuple(gm["holes"][3 * k]["drop_from"])
        table = b.turn_distance(t, goal, traffic.ROT, traffic.REV, traffic.DIRS)
        assert t.plan("R", start, 1, goal, 0)["states"][-1][2] == table[(start, 1)]


def test_goals_through_the_bridge_logic_collide():
    need_repo()
    near, touch, peak = b.head_on(5.0)
    assert near < 0.52 and 3 < touch < 5 and peak > 100
