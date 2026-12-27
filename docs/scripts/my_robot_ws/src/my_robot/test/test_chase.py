"""The hunter's arithmetic, without ROS and without turtles."""
import math

from my_robot.chase import nearest, steer


def test_nearest():
    assert nearest((0, 0, 0), {"far": (5, 5), "near": (1, 0)}) == "near"
    assert nearest((0, 0, 0), {}) is None


def test_straight_ahead():
    v, w, distance = steer((0, 0, 0), (1, 0))
    assert v > 0 and w == 0 and distance == 1


def test_target_behind_turns_without_running():
    v, w, _ = steer((0, 0, 0), (-1, 0.001))
    assert v == 0 and w > 0


def test_takes_the_short_way_round():
    """Looking at 170 degrees, target at -170 degrees: 20 degrees to the left, not 340 to the right."""
    a = math.radians(-170)
    _, w, _ = steer((0, 0, math.radians(170)), (math.cos(a), math.sin(a)), gain_w=1.0)
    assert math.isclose(math.degrees(w), 20, abs_tol=1e-6)


def test_always_arrives():
    """From any heading: simulated at 20 Hz until it is within reach."""
    for k in range(12):
        x, y, th = 0.0, 0.0, k * math.pi / 6
        for _ in range(200):
            v, w, distance = steer((x, y, th), (3.0, 2.0))
            if distance < 0.5:
                break
            x, y, th = x + 0.05 * v * math.cos(th), y + 0.05 * v * math.sin(th), th + 0.05 * w
        assert distance < 0.5, k
