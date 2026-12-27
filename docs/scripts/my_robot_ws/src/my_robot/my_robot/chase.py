"""How to run after something, without ROS: a pose is (x, y, theta), a target is (x, y)."""
import math


# --8<-- [start:chase]
def nearest(pose, targets):
    """Name of the target closest to the pose, or None. targets = {name: (x, y)}."""
    return min(targets, key=lambda name: math.dist(pose[:2], targets[name]), default=None)


def steer(pose, target, gain_v=1.5, gain_w=6.0, v_max=3.0):
    """Speed [m/s], turning rate [rad/s] and distance [m] that take the pose to the target."""
    dx, dy = target[0] - pose[0], target[1] - pose[1]
    distance = math.hypot(dx, dy)
    error = math.atan2(dy, dx) - pose[2]
    error = math.atan2(math.sin(error), math.cos(error))          # the short way round, never more than half a turn
    v = min(gain_v * distance, v_max) * max(0.0, math.cos(error))  # do not run while looking the other way
    return v, gain_w * error, distance
# --8<-- [end:chase]
