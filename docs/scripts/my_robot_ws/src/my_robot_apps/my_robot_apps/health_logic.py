"""Decides whether the robot may drive. No ROS in here, so it can be tested in a millisecond."""
from dataclasses import dataclass

OK, SLOW, STOP = 0, 1, 2                # the constants of my_robot_interfaces/msg/Health


# --8<-- [start:rules]
@dataclass
class Rules:
    scan_timeout: float = 0.5           # s, five turns of a 10 Hz LiDAR
    odom_timeout: float = 0.5           # s, 25 messages at 50 Hz
    volt_slow: float = 10.8             # V, a 3S battery at 3.6 V per cell
    volt_stop: float = 9.9              # V, 3.3 V per cell: below this the cells are damaged
    slow_speed: float = 0.12            # m/s
    full_speed: float = 0.30            # m/s


def judge(rules, scan_age, odom_age, volts):
    """Ages in s since the last message, volts None when there is no gauge. Returns level, speed limit, reasons."""
    found = []
    if scan_age > rules.scan_timeout:
        found.append((STOP, f"no scan for {scan_age:.1f} s"))
    if odom_age > rules.odom_timeout:
        found.append((STOP, f"no odometry for {odom_age:.1f} s"))
    if volts is not None and volts < rules.volt_stop:
        found.append((STOP, f"battery empty: {volts:.1f} V"))
    elif volts is not None and volts < rules.volt_slow:
        found.append((SLOW, f"battery low: {volts:.1f} V"))
    level = max((n for n, _ in found), default=OK)
    return level, {OK: rules.full_speed, SLOW: rules.slow_speed, STOP: 0.0}[level], [text for _, text in found]
# --8<-- [end:rules]


# --8<-- [start:latch]
class Latch:
    """Worse news passes at once; better news only after it has held for `calm` seconds."""

    def __init__(self, calm=2.0):
        self.calm, self.level, self.since = calm, STOP, None

    def update(self, level, now):
        if level >= self.level:
            self.level, self.since = level, None
        elif self.since is None:
            self.since = now
        elif now - self.since >= self.calm:
            self.level, self.since = level, None
        return self.level
# --8<-- [end:latch]
