import math
from pathlib import Path

import pytest
import yaml

from uav_nav.core import geometry
from uav_nav.core.route import absolute_route, parse_offsets

VARIANT = (Path(__file__).resolve().parents[2]
           / 'uav_nav_bringup' / 'config' / 'variant_40.yaml')


def test_path_length():
    assert geometry.path_length([(0, 0), (3, 4), (3, 5)]) == 6
    assert geometry.path_length([(1, 1)]) == 0
    assert geometry.path_length([]) == 0


def test_waypoint_error_formula():
    assert geometry.waypoint_error((1.0, 2.0), (1.3, 2.4)) == pytest.approx(0.5)


@pytest.mark.parametrize('x, expected', [(0.19, True), (0.2, True), (0.201, False)])
def test_reaching_tolerance_boundary(x, expected):
    assert geometry.is_reached((x, 0.0), (0.0, 0.0), 0.2) is expected


def test_count_turns_ignores_straight_points():
    assert geometry.count_turns([(0, 0), (1, 0), (2, 0), (2, 1)]) == 1


def test_turn_angle_wraps():
    assert geometry.turn_angle((0, 0), (-1, 0.1), (-2, 0)) == pytest.approx(2 * math.atan(0.1))


def test_count_moves():
    assert geometry.count_moves([(0, 0), (0, 1), (1, 2), (2, 2), (3, 3)]) == (2, 2)


def test_projection_is_limited_to_segment():
    assert geometry.project_on_segment((5, 1), (0, 0), (2, 0)) == ((2.0, 0.0), 1.0)
    assert geometry.project_on_segment((1, 1), (0, 0), (2, 0)) == ((1.0, 0.0), 0.5)
    assert geometry.project_on_segment((1, 1), (3, 3), (3, 3)) == ((3, 3), 0.0)


def test_absolute_route_subtracts_offsets():
    assert absolute_route((8.0, 3.0), [(5.5, -1.0), (4.0, 0.5)]) == [(2.5, 4.0), (4.0, 2.5)]


def test_variant_route_is_r12():
    config = yaml.safe_load(VARIANT.read_text())
    route = config['mission_manager']['ros__parameters']['route']
    assert parse_offsets(route) == [
        (5.8, -1.1), (8.2, -0.1), (7.0, 1.4), (5.2, 0.5), (4.0, -0.4)]
    assert config['planner']['ros__parameters'] == {
        'algorithm': 'C', 'clearance': 0.5, 'smoothing': 'converge'}
    assert config['path_follower']['ros__parameters']['max_speed'] == 0.5


@pytest.mark.parametrize('flat', [[1, 2, 3], [1, 2, 3, 4, 5, 6], []])
def test_invalid_routes(flat):
    with pytest.raises(ValueError):
        parse_offsets(flat)
