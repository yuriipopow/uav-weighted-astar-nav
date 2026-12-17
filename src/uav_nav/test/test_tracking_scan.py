import math

import numpy as np
import pytest

from uav_nav.core.scan import ScanView, yaw_from_quaternion
from uav_nav.core.tracking import altitude_command, PathTracker, TrackingSettings

DT = 0.05


def fly(points, start=None, settings=None, steps=4000):
    tracker = PathTracker(settings or TrackingSettings())
    tracker.set_path(points)
    position = start or points[0]
    track, speeds = [position], []
    for _ in range(steps):
        command = tracker.command(position, DT)
        position = (position[0] + command.vx * DT, position[1] + command.vy * DT)
        track.append(position)
        speeds.append(command.speed)
        if math.dist(position, points[-1]) < 0.05:
            break
    return track, speeds


def test_no_command_without_path():
    tracker = PathTracker(TrackingSettings())
    assert tracker.command((0, 0), DT).speed == 0.0
    assert tracker.remaining((0, 0)) == 0.0


def test_goal_is_reached_within_speed_limit():
    track, speeds = fly([(0.0, 0.0), (3.0, 0.0), (3.0, 2.0)])
    assert math.dist(track[-1], (3.0, 2.0)) < 0.05
    assert max(speeds) <= 0.5 + 1e-9


def test_speed_decreases_near_goal():
    _, speeds = fly([(0.0, 0.0), (4.0, 0.0)])
    assert speeds[-1] < 0.5 * max(speeds)
    assert speeds[-1] >= 0.12 - 1e-9


def test_acceleration_is_limited():
    _, speeds = fly([(0.0, 0.0), (4.0, 0.0)])
    assert speeds[0] == pytest.approx(0.025)
    assert max(np.diff(speeds)) <= 0.5 * DT + 1e-9


def test_speed_is_reduced_at_sharp_corner():
    track, speeds = fly([(0.0, 0.0), (3.0, 0.0), (3.0, 3.0)])
    near = [v for p, v in zip(track, speeds) if math.dist(p, (3.0, 0.0)) < 0.2]
    assert min(near) < 0.8 * max(speeds)


def test_corner_deviation_is_small():
    track, _ = fly([(0.0, 0.0), (3.0, 0.0), (3.0, 3.0)])
    deviation = max(min(abs(y), abs(x - 3.0)) for x, y in track)
    assert deviation < 0.15


def test_start_away_from_path_converges():
    track, _ = fly([(0.0, 0.0), (4.0, 0.0)], start=(0.0, 0.3))
    assert abs(track[-1][1]) < 0.05


def test_obstacle_stops_motion():
    tracker = PathTracker(TrackingSettings())
    tracker.set_path([(0.0, 0.0), (4.0, 0.0)])
    command = tracker.command((0.0, 0.0), DT, lambda heading: 0.39)
    assert command.obstacle_stop and command.speed == 0.0


def test_obstacle_slows_motion():
    tracker = PathTracker(TrackingSettings(acceleration=100.0))
    tracker.set_path([(0.0, 0.0), (4.0, 0.0)])
    assert tracker.command((0, 0), DT, lambda heading: 2.0).speed == pytest.approx(0.5)
    assert tracker.command((0, 0), DT, lambda heading: 0.65).speed == pytest.approx(0.25)


def test_clear_stops_motion():
    tracker = PathTracker(TrackingSettings())
    tracker.set_path([(0.0, 0.0), (4.0, 0.0)])
    tracker.clear()
    assert not tracker.has_path and tracker.command((0, 0), DT).speed == 0.0


def test_command_at_goal_is_zero():
    tracker = PathTracker(TrackingSettings())
    tracker.set_path([(0.0, 0.0), (1.0, 0.0)])
    assert tracker.command((1.0, 0.0), DT).speed == 0.0


def test_remaining_distance():
    tracker = PathTracker(TrackingSettings())
    tracker.set_path([(0.0, 0.0), (3.0, 0.0), (3.0, 2.0)])
    assert tracker.remaining((1.0, 0.1)) == pytest.approx(4.0)


def test_altitude_command_is_limited():
    assert altitude_command(1.0, 1.5, 0.8, 0.3) == 0.3
    assert altitude_command(3.0, 1.5, 0.8, 0.3) == -0.3
    assert altitude_command(1.4, 1.5, 0.8, 0.3) == pytest.approx(0.08)


def scan(ranges):
    return ScanView(ranges, -math.pi, 2 * math.pi / len(ranges), 0.1, 10.0)


def test_invalid_ranges_are_ignored():
    view = scan([math.inf, math.nan, 0.01, 10.0, 2.0, 3.0, math.inf, math.inf])
    assert view.min_range == 2.0
    assert view.ranges.size == 2


def test_empty_scan_has_infinite_range():
    view = scan([math.inf] * 8)
    assert math.isinf(view.min_range) and math.isinf(view.sector_min(0.0, 0.5))
    assert view.to_points(0, 0, 0).shape == (0, 2)


def test_sector_wraps_around_pi():
    view = scan([1.0, 5.0, 5.0, 5.0, 5.0, 5.0, 5.0, 2.0])
    assert view.sector_min(math.pi, 0.1) == 1.0
    assert view.sector_min(math.pi, 0.9) == 1.0
    assert view.sector_min(0.0, 0.5) == 5.0


def test_scan_points_use_pose():
    view = ScanView([2.0], 0.0, 0.1, 0.1, 10.0)
    assert view.to_points(1.0, 1.0, math.pi / 2)[0] == pytest.approx([1.0, 3.0])
    assert view.to_points(1.0, 1.0, 0.0, max_distance=1.0).shape == (0, 2)


def test_yaw_from_quaternion():
    half = math.radians(30) / 2
    assert yaw_from_quaternion(0, 0, math.sin(half), math.cos(half)) == pytest.approx(
        math.radians(30))
