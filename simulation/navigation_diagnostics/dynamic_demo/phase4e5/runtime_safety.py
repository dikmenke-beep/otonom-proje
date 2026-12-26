"""Checks shared by the trigger, handoff, runtime guard and mission supervisor."""
from math import isfinite

SPEED_CAP_MPS = .10
# Absolute allowance for simulator arithmetic roundoff (observed cruise residuals up to 1.16e-10 m/s).
# The stopping model always uses SPEED_CAP_MPS itself.
SPEED_ROUNDOFF_MPS = 2e-10
FRAME_LIMIT_NS = 500_000_000


def valid_robot_speed(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and isfinite(value) and 0 <= value <= SPEED_CAP_MPS + SPEED_ROUNDOFF_MPS)


def frame_outage(now_wall_ns, last):
    if not last:
        return True
    age = now_wall_ns - last['validated_wall_ns']
    return age < 0 or age > FRAME_LIMIT_NS


def stale_heartbeat(now_wall_ns, heartbeat):
    return any(not 0 <= now_wall_ns - heartbeat[key] <= bound for key, bound in (
        ('wall_ns', 1_000_000_000), ('scan_receipt_ns', 2_500_000_000),
        ('clock_receipt_ns', 1_000_000_000)))


def common_transform_time(sim_s, pose_s, odom_s, edges):
    required = ('odom', 'map')
    if not all(key in edges for key in required):
        return None
    stamp = min(pose_s, odom_s, *(edges[key][0] for key in required))
    return stamp if stamp > 0 and 0 <= sim_s - stamp <= .10 else None


def causal_tracking(rows, sim_s):
    return next((row for row in reversed(rows) if row[0] <= sim_s), None)


class FrameFreshness:
    def __init__(self):
        self.last = None

    def validate(self, context, now_wall_ns):
        if context is None:
            return False
        stamps = ('pose_source_sim_s', 'odom_source_sim_s', 'transform_source_sim_s')
        if self.last and any(context[key] <= self.last[key] for key in stamps):
            return False
        self.last = dict(context, validated_wall_ns=now_wall_ns)
        return True
