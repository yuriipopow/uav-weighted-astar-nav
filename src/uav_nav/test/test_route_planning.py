import pytest

from uav_nav.core.geometry import distance
from uav_nav.core.grid import GridGeometry, OccupancyMap
from uav_nav.core.obstacles import placement_allowed, point_ahead
from uav_nav.core.planners import create_planner
from uav_nav.core.route_planning import (
    PlanningSettings, remaining_segments, RoutePlanningService)


@pytest.fixture
def service():
    return RoutePlanningService(create_planner('C'), PlanningSettings())


@pytest.fixture
def room():
    return OccupancyMap.filled(GridGeometry(0.05, 0.0, 0.0, 160, 120))


def add_box(occupancy, x, y, size):
    steps = int(size / 0.05)
    occupancy.mark_points([
        (x - size / 2 + (i + 0.5) * 0.05, y - size / 2 + (j + 0.5) * 0.05)
        for i in range(steps) for j in range(steps)])


def clearance(occupancy, points, box, size):
    best = 1e9
    for a, b in zip(points, points[1:]):
        for k in range(101):
            x, y = a[0] + (b[0] - a[0]) * k / 100, a[1] + (b[1] - a[1]) * k / 100
            dx = max(abs(x - box[0]) - size / 2, 0.0)
            dy = max(abs(y - box[1]) - size / 2, 0.0)
            best = min(best, (dx * dx + dy * dy) ** 0.5)
    return best


def test_free_room_gives_straight_path(service, room):
    plan = service.plan(room, (1.0, 1.0), (6.0, 3.0))
    assert plan.found
    assert plan.points == [(1.0, 1.0), (6.0, 3.0)]
    assert plan.length == pytest.approx(distance((1.0, 1.0), (6.0, 3.0)))
    assert plan.raw_length > plan.length
    assert plan.turns == 0 and plan.diagonal_moves > 0 and plan.time_ms > 0


def test_detour_keeps_clearance(service, room):
    add_box(room, 4.0, 3.0, 0.4)
    plan = service.plan(room, (1.0, 3.0), (7.0, 3.0))
    assert plan.found and plan.turns >= 1
    assert clearance(room, plan.points, (4.0, 3.0), 0.4) >= 0.45


def test_goal_too_close_to_obstacle(service, room):
    add_box(room, 6.0, 3.0, 0.4)
    plan = service.plan(room, (1.0, 3.0), (6.4, 3.0))
    assert not plan.found
    assert 'відступ' in plan.reason


def test_closed_goal(service, room):
    room.data[:, 80] = 100
    plan = service.plan(room, (1.0, 3.0), (7.0, 3.0))
    assert not plan.found
    assert plan.expanded > 0 and plan.reason


def test_failed_plan_has_float_metrics(service, room):
    add_box(room, 5.0, 3.0, 0.4)
    plan = service.plan(room, (1.0, 3.0), (5.0, 3.0))
    assert not plan.found
    assert all(type(value) is float for value in (plan.length, plan.raw_length, plan.time_ms))


def test_goal_outside_known_map(service, room):
    plan = service.plan(room, (1.0, 1.0), (10.0, 1.0))
    assert plan.found and plan.points[-1] == (10.0, 1.0)


def test_escape_from_new_obstacle(service, room):
    add_box(room, 3.0, 3.0, 0.4)
    start = (2.5, 3.0)
    plan = service.plan(room, start, (6.0, 3.0))
    assert plan.found
    assert plan.points[0] == start
    assert clearance(room, plan.points[1:], (3.0, 3.0), 0.4) >= 0.45


def test_start_without_free_cells(service, room):
    room.data[:] = 100
    room.data[110:, 150:] = 0
    plan = service.plan(room, (1.0, 1.0), (1.2, 1.0))
    assert not plan.found


def test_start_surrounded(room):
    service = RoutePlanningService(
        create_planner('C'), PlanningSettings(escape_distance=0.2))
    add_box(room, 1.5, 3.0, 1.0)
    plan = service.plan(room, (1.5, 3.0), (6.0, 3.0))
    assert not plan.found and 'вільних клітин' in plan.reason


def test_zero_length_route(service, room):
    plan = service.plan(room, (1.01, 1.01), (1.02, 1.02))
    assert plan.found and len(plan.points) == 2


def test_conflict_detection(service, room):
    plan = service.plan(room, (1.0, 3.0), (7.0, 3.0))
    assert service.first_conflict(room, plan.points, (1.0, 3.0)) is None
    add_box(room, 5.0, 3.0, 0.4)
    conflict = service.first_conflict(room, plan.points, (1.0, 3.0))
    assert conflict is not None and 4.0 < conflict[0] < 5.0


def test_passed_obstacle_is_not_a_conflict(service, room):
    plan = service.plan(room, (1.0, 3.0), (7.0, 3.0))
    add_box(room, 3.0, 3.0, 0.4)
    assert service.first_conflict(room, plan.points, (5.0, 3.0)) is None


def test_map_noise_does_not_block_route(service, room):
    add_box(room, 4.0, 3.0, 0.4)
    plan = service.plan(room, (1.0, 3.0), (7.0, 3.0))
    room.data[:-1] |= room.data[1:]
    assert service.first_conflict(room, plan.points, (1.0, 3.0)) is None


def test_remaining_segments_start_from_projection():
    segments = remaining_segments([(0, 0), (4, 0), (4, 4)], (1.0, 0.3))
    assert segments == [((1.0, 0.0), (4, 0)), ((4, 0), (4, 4))]


def test_point_ahead():
    path = [(0, 0), (4, 0), (4, 4)]
    assert point_ahead(path, (1.0, 0.0), 2.0) == (3.0, 0.0)
    assert point_ahead(path, (3.0, 0.0), 2.0) == (4.0, 1.0)
    assert point_ahead(path, (4.0, 3.0), 2.0) is None
    assert point_ahead([], (0, 0), 1.0) is None


@pytest.mark.parametrize('point, allowed', [
    ((3.0, 0.0), True), ((0.5, 0.0), False), ((5.5, 0.0), False)])
def test_placement_rules(point, allowed):
    assert placement_allowed(point, (0.0, 0.0), [(6.0, 0.0)], 1.0, 0.8) is allowed
