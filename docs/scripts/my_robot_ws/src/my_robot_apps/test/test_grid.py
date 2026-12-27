"""The map functions of explore and clean, on maps small enough to check by eye."""
import numpy as np

from my_robot_apps.grid import covered, distances, frontiers, measure, next_strip, passable, strips, viewpoints


def room(text):
    """'#' wall, '.' free, '?' unknown."""
    return np.array([[{"#": 100, ".": 0, "?": -1}[c] for c in row] for row in text.split()])


def test_robot_does_not_fit_next_to_a_wall():
    ok = passable(room("##### #...# #...# #...# #####"), 1.0)
    assert ok.sum() == 1 and ok[2, 2]


def test_distances_go_around_a_wall():
    d = distances(room("....  .##.  ....") == 0, (1, 0))
    assert d[1, 3] == 5 and d[1, 1] == -1


def test_frontier_is_the_edge_of_the_known():
    g = room("####? #...? #...? ####?")
    groups = frontiers(g, 2)
    assert len(groups) == 1 and {tuple(c) for c in groups[0]} == {(1, 3), (2, 3)}
    assert frontiers(g, 3) == [] and frontiers(room("### #.# ###"), 1) == []


def test_nearest_frontier_first_and_unreachable_left_out():
    g = room("?....#.? ?....#.?")
    found = viewpoints(frontiers(g, 2), distances(g == 0, (0, 3)), 1.0)
    assert len(found) == 1 and found[0][0] == 2


def test_strips_stop_at_obstacles():
    ok = room("...... ...... ..##.. ......") == 0
    assert strips(ok, 2, 1) == [(0, 0, 5), (2, 0, 1), (2, 4, 5)]


def test_next_strip_starts_at_the_nearer_end():
    ok = np.ones((3, 6), bool)
    assert next_strip([(0, 0, 5), (2, 0, 5)], ok, (1, 5)) == (1, (0, 0, 5), True)
    assert next_strip([], ok, (1, 5)) is None


def test_coverage():
    ok = np.ones((3, 10), bool)
    assert covered(ok, [(1, x) for x in range(10)], 1.0) == 1.0
    assert covered(ok, [(1, 0)], 0.5) == 1 / 30


def test_measure_of_a_corner():
    length, turn, gap = measure(np.array([(0.0, 0.0), (1.0, 0.0), (1.0, 2.0)]), np.array([(1.5, 1.0), (9.0, 9.0)]))
    assert length == 3.0 and abs(turn - np.pi / 2) < 1e-9 and abs(gap - np.hypot(0.5, 1.0)) < 1e-9
