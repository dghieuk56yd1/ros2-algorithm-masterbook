"""A marker that RViz cannot show raises no error, so the usual mistakes are looked for here."""
import math

import pytest

pytest.importorskip("rclpy")
from std_msgs.msg import Header  # noqa: E402
from visualization_msgs.msg import Marker  # noqa: E402

from my_robot.gate_view import scene  # noqa: E402

HEADER = Header(frame_id="laser_frame")


@pytest.mark.parametrize("distance, v, v_max", [(0.8, 0.2, 0.25), (0.0, 0.0, 0.0), (math.inf, 0.3, math.inf)])
def test_every_marker_can_be_seen(distance, v, v_max):
    markers = scene(HEADER, distance, v, v_max, 0.16).markers
    assert len({(m.ns, m.id) for m in markers}) == len(markers)                 # the same pair would replace each other
    for m in markers:
        q = m.pose.orientation
        assert m.header.frame_id == "laser_frame"
        assert m.color.a > 0 and m.scale.z > 0
        assert q.x**2 + q.y**2 + q.z**2 + q.w**2 == pytest.approx(1)
        assert math.isfinite(m.pose.position.x) and math.isfinite(m.scale.x)    # one inf and RViz drops the marker


def test_the_bar_stands_at_the_obstacle_and_goes_away_with_it():
    bar = scene(HEADER, 0.8, 0.2, 0.25, 0.16).markers[1]
    assert bar.action == Marker.ADD and bar.pose.position.x == pytest.approx(0.8)
    assert scene(HEADER, math.inf, 0.2, math.inf, 0.16).markers[1].action == Marker.DELETE
