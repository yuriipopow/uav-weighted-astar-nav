import math

import pytest

from uav_nav.core.grid import (
    cells_on_segment, GridGeometry, OccupancyMap, PlanningGrid, segment_is_free, UNKNOWN)

GEOMETRY = GridGeometry(resolution=0.05, origin_x=-2.0, origin_y=1.0, width=100, height=80)


@pytest.mark.parametrize('point, cell', [
    ((-2.0, 1.0), (0, 0)),
    ((-1.96, 1.04), (0, 0)),
    ((-1.93, 1.12), (2, 1)),
    ((-2.01, 0.99), (-1, -1)),
])
def test_world_to_cell_uses_floor(point, cell):
    assert GEOMETRY.world_to_cell(*point) == cell


def test_cell_centre_returns_to_same_cell():
    for cell in [(0, 0), (79, 99), (13, 57)]:
        assert GEOMETRY.world_to_cell(*GEOMETRY.cell_to_world(*cell)) == cell


def test_contains_rejects_outside_cells():
    assert GEOMETRY.contains(79, 99)
    assert not GEOMETRY.contains(80, 0)
    assert not GEOMETRY.contains(0, -1)


def test_inflation_respects_clearance(make_grid):
    grid = make_grid('.......\n.......\n...#...\n.......\n.......', clearance=2.0)
    assert not grid.is_free(2, 3)
    assert not grid.is_free(2, 4)
    assert not grid.is_free(1, 2)
    assert grid.is_free(2, 5)
    assert grid.is_free(0, 3)


def test_map_without_obstacles_has_infinite_distance(make_grid):
    grid = make_grid('...\n...')
    assert math.isinf(grid.distance[0, 0])
    assert not grid.blocked.any()


def test_unknown_cells_are_passable_but_expensive(make_grid):
    grid = make_grid('.?', unknown_penalty=2.0)
    assert grid.is_free(0, 1)
    assert grid.cell_cost(0, 0) == 1.0
    assert grid.cell_cost(0, 1) == 3.0


def test_expanded_map_contains_points_and_keeps_data():
    small = OccupancyMap.filled(GridGeometry(0.5, 0.0, 0.0, 4, 4))
    small.mark_points([(0.6, 1.1)])
    big = small.expanded_to([(-3.0, -1.0), (5.0, 6.0)], margin=1.0)
    for point in [(-3.0, -1.0), (5.0, 6.0)]:
        assert big.geometry.contains(*big.geometry.world_to_cell(*point))
    assert big.data[big.geometry.world_to_cell(0.6, 1.1)] == 100
    assert big.data[big.geometry.world_to_cell(-3.0, -1.0)] == UNKNOWN


def test_expansion_is_not_needed_for_inner_points():
    small = OccupancyMap.filled(GridGeometry(0.5, 0.0, 0.0, 10, 10))
    assert small.expanded_to([(2.0, 2.0)], margin=1.0).data.shape == (10, 10)


def test_mark_points_ignores_points_outside():
    occupancy = OccupancyMap.filled(GridGeometry(1.0, 0.0, 0.0, 2, 2))
    occupancy.mark_points([(50.0, 50.0)])
    assert not occupancy.data.any()


def test_nearest_free_cell(make_grid):
    grid = make_grid('.....\n.###.\n.###.\n.###.\n.....')
    assert grid.nearest_free((0, 0), 1.0) == (0, 0)
    assert grid.nearest_free((2, 2), 3.0) in [(0, 2), (2, 0), (4, 2), (2, 4)]
    assert grid.nearest_free((2, 2), 1.0) is None
    assert grid.nearest_free((9, 9), 3.0) is None


def test_nearest_free_is_none_when_everything_is_blocked(make_grid):
    assert make_grid('##\n##').nearest_free((0, 0), 2.0) is None


def test_segment_cells_are_symmetric_and_connected():
    forward = cells_on_segment((0, 0), (3, 7))
    backward = cells_on_segment((3, 7), (0, 0))
    assert set(forward) == set(backward)
    assert forward[0] == (0, 0) and forward[-1] == (3, 7)


def test_diagonal_segment_includes_corner_cells():
    assert set(cells_on_segment((0, 0), (1, 1))) == {(0, 0), (0, 1), (1, 0), (1, 1)}


def test_segment_does_not_cut_corner(make_grid):
    grid = make_grid('.#\n..')
    assert not segment_is_free(grid, (0, 0), (1, 1))
    assert segment_is_free(grid, (0, 0), (1, 0))


def test_segment_unknown_cells_are_optional(make_grid):
    grid = make_grid('.?.')
    assert segment_is_free(grid, (0, 0), (0, 2))
    assert not segment_is_free(grid, (0, 0), (0, 2), allow_unknown=False)


def test_occupied_threshold():
    occupancy = OccupancyMap.filled(GridGeometry(1.0, 0.0, 0.0, 2, 1), value=60)
    assert not PlanningGrid(occupancy, 0.5, occupied_threshold=65).occupied.any()
    assert PlanningGrid(occupancy, 0.5, occupied_threshold=50).occupied.all()
