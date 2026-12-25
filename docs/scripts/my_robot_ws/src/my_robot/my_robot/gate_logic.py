"""Pure functions of the safety gate. No ROS here, so they can be tested without a robot."""
import math


# --8<-- [start:clearance]
def clearance(ranges, angle_min, angle_increment, range_min, range_max, half_width):
    """Forward distance x [m] to the nearest return inside the corridor |y| <= half_width.

    REP 117: +inf is "nothing there", nan is "failed", -inf is "too close to measure".
    Anything shorter than range_min in the front half counts as contact, 0 m: when unsure, stop.
    """
    nearest = math.inf
    for i, r in enumerate(ranges):
        angle = angle_min + i * angle_increment
        if math.isnan(r) or r > range_max or math.cos(angle) <= 0:
            continue
        if r < range_min:
            return 0.0
        x, y = r * math.cos(angle), r * math.sin(angle)
        if abs(y) <= half_width:
            nearest = min(nearest, x)
    return nearest
# --8<-- [end:clearance]


# --8<-- [start:limit]
def speed_limit(distance, margin, reaction, decel):
    """Largest speed [m/s] that still stops `margin` [m] before an obstacle `distance` [m] ahead."""
    free = distance - margin
    if free <= 0:
        return 0.0
    if math.isinf(free):
        return math.inf
    b = decel * reaction
    return math.sqrt(b * b + 2 * decel * free) - b


def limit_twist(v, w, v_max):
    """Slow down without leaving the arc: v and w share one factor. Turning and reversing pass."""
    if v <= v_max:
        return v, w
    return v_max, w * v_max / v
# --8<-- [end:limit]
