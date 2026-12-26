import math

from robot_bringup.calib_math import (
    mean_steady, new_max_wheel_speed, new_track_width, path_length, unwrap_total_yaw)
from robot_bringup.scan_filter import filter_ranges


def test_unwrap_full_turn():
    yaws = [math.atan2(math.sin(a), math.cos(a)) for a in [i * 0.1 for i in range(64)]]
    assert abs(unwrap_total_yaw(yaws) - 6.3) < 1e-6


def test_unwrap_negative():
    yaws = [math.atan2(math.sin(-a), math.cos(-a)) for a in [i * 0.2 for i in range(20)]]
    assert abs(unwrap_total_yaw(yaws) + 3.8) < 1e-6


def test_path_length():
    assert abs(path_length([(0, 0), (3, 4), (3, 5)]) - 6.0) < 1e-9


def test_mean_steady_skips_acceleration():
    samples = [(0.0, 0.0), (0.5, 0.1), (1.5, 0.2), (2.0, 0.2)]
    assert abs(mean_steady(samples, 0.0, 2.0) - 0.2) < 1e-9


def test_speed_correction():
    assert abs(new_max_wheel_speed(0.6, 0.2, 0.15) - 0.45) < 1e-9


def test_track_correction():
    assert abs(new_track_width(0.45, 0.8, -0.6) - 0.6) < 1e-9


def test_filter_min_range_and_angles():
    n = 360
    ranges = [1.0] * n
    ranges[0] = 0.05
    out = filter_ranges(ranges, -math.pi, 2 * math.pi / n, 0.12, 10.0, [(170.0, 190.0)])
    assert math.isinf(out[0])                       # cok yakin (ve 180 derece)
    assert math.isinf(out[5])                       # -175 derece = 185 -> kapali aralik
    assert out[90] == 1.0                           # -90 derece acik
    assert out[180] == 1.0                          # 0 derece (on) acik


def test_filter_wraparound():
    n = 360
    out = filter_ranges([2.0] * n, -math.pi, 2 * math.pi / n, 0.1, 10.0, [(350.0, 10.0)])
    assert math.isinf(out[180]) and math.isinf(out[185]) and out[200] == 2.0
