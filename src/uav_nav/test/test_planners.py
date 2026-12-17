import math
import random

import pytest

from uav_nav.core.planners import (
    BestFirstPlanner, create_planner, diagonal, euclidean, manhattan, PRESETS, SQRT2)

WALL = """
..........
.....#....
.....#....
.....#....
.....#....
.........."""


def test_heuristics_values():
    assert manhattan((0, 0), (3, 4)) == 7
    assert euclidean((0, 0), (3, 4)) == 5
    assert diagonal((0, 0), (3, 4)) == pytest.approx(1 + 3 * SQRT2)


def test_straight_path_cost(make_grid):
    result = create_planner('C').search(make_grid('.....'), (0, 0), (0, 4))
    assert result.cells == [(0, i) for i in range(5)]
    assert result.cost == 4


def test_path_goes_around_wall(make_grid):
    grid = make_grid(WALL)
    result = create_planner('C').search(grid, (3, 2), (3, 8))
    assert result.found
    assert result.cells[0] == (3, 2) and result.cells[-1] == (3, 8)
    assert all(grid.is_free(*cell) for cell in result.cells)


@pytest.mark.parametrize('code', PRESETS)
def test_moves_match_neighbourhood_model(make_grid, code):
    result = create_planner(code).search(make_grid(WALL), (3, 2), (3, 8))
    for a, b in zip(result.cells, result.cells[1:]):
        step = abs(a[0] - b[0]) + abs(a[1] - b[1])
        assert step == 1 or (code != 'A' and step == 2 and a[0] != b[0] and a[1] != b[1])


def test_diagonal_between_obstacles_is_forbidden(make_grid):
    assert not create_planner('C').search(make_grid('.#\n#.'), (0, 0), (1, 1)).found


def test_corner_cutting_is_forbidden(make_grid):
    result = create_planner('C').search(make_grid('.#\n..'), (0, 0), (1, 1))
    assert result.cells == [(0, 0), (1, 0), (1, 1)]


def test_no_path_returns_empty_result(make_grid):
    result = create_planner('C').search(make_grid('..#..\n..#..'), (0, 0), (0, 4))
    assert not result.found
    assert result.expanded == 4
    assert math.isinf(result.cost)


@pytest.mark.parametrize('start, goal', [((0, 2), (0, 0)), ((0, 0), (0, 2)), ((0, 0), (5, 5))])
def test_blocked_or_outside_endpoints(make_grid, start, goal):
    assert not create_planner('C').search(make_grid('..#'), start, goal).found


def test_start_equals_goal(make_grid):
    result = create_planner('C').search(make_grid('..'), (0, 0), (0, 0))
    assert result.cells == [(0, 0)] and result.cost == 0


def test_unknown_area_is_avoided_when_detour_is_cheaper(make_grid):
    grid = make_grid('.???.\n.....', unknown_penalty=5.0)
    result = create_planner('C').search(grid, (0, 0), (0, 4))
    assert not any(grid.unknown[cell] for cell in result.cells)


def random_grid(make_grid, seed, size=25):
    generator = random.Random(seed)
    rows = [''.join('#' if generator.random() < 0.25 else '.' for _ in range(size))
            for _ in range(size)]
    rows[0] = '.' + rows[0][1:]
    rows[-1] = rows[-1][:-1] + '.'
    return make_grid('\n'.join(rows)), (0, 0), (size - 1, size - 1)


@pytest.mark.parametrize('seed', range(15))
def test_weighted_astar_cost_is_bounded(make_grid, seed):
    grid, start, goal = random_grid(make_grid, seed)
    optimal = create_planner('D').search(grid, start, goal)
    astar = create_planner('B').search(grid, start, goal)
    weighted = create_planner('C').search(grid, start, goal)
    assert optimal.found == astar.found == weighted.found
    if optimal.found:
        assert astar.cost == pytest.approx(optimal.cost)
        assert optimal.cost - 1e-9 <= weighted.cost <= 1.5 * optimal.cost + 1e-9


def test_weight_reduces_expanded_cells(make_grid):
    grid = make_grid('\n'.join(['.' * 40] * 40))
    expanded = {code: create_planner(code).search(grid, (2, 2), (20, 37)).expanded
                for code in 'BCD'}
    assert expanded['C'] <= expanded['B'] < expanded['D']


@pytest.mark.parametrize('options', [
    {'heuristic': 'magic'}, {'connectivity': 6}, {'weight': -1.0}])
def test_invalid_planner_settings(options):
    with pytest.raises(ValueError):
        BestFirstPlanner(**options)


def test_unknown_algorithm_code():
    with pytest.raises(ValueError):
        create_planner('Z')


def test_variant_uses_weighted_astar():
    assert PRESETS['C'] == {'heuristic': 'diagonal', 'connectivity': 8, 'weight': 1.5}
