import pytest

from uav_nav.core.geometry import count_turns, path_length
from uav_nav.core.grid import segment_is_free
from uav_nav.core.planners import create_planner
from uav_nav.core.smoothing import merge_collinear, smooth, smoothing_pass

FIELD = '\n'.join(['.' * 30] * 20)
OBSTACLES = '\n'.join(
    ''.join('#' if 8 <= c <= 10 and r < 12 or 18 <= c <= 20 and r > 6 else '.'
            for c in range(30)) for r in range(20))


def search(grid, start=(2, 1), goal=(15, 28)):
    return create_planner('C').search(grid, start, goal).cells


def test_merge_collinear_keeps_corners():
    cells = [(0, 0), (0, 1), (0, 2), (1, 3), (2, 4), (2, 5)]
    assert merge_collinear(cells) == [(0, 0), (0, 2), (2, 4), (2, 5)]


def test_merge_collinear_keeps_reversal():
    assert merge_collinear([(0, 0), (0, 3), (0, 1)]) == [(0, 0), (0, 3), (0, 1)]


@pytest.mark.parametrize('cells', [[(0, 0)], [(0, 0), (4, 5)]])
def test_short_paths_are_unchanged(make_grid, cells):
    assert smooth(make_grid(FIELD), cells, 'converge')[0] == cells


def test_off_mode_preserves_length(make_grid):
    grid = make_grid(OBSTACLES)
    cells = search(grid)
    points, passes = smooth(grid, cells, 'off')
    assert passes == 0
    assert path_length(points) == pytest.approx(path_length(cells))


def test_free_field_becomes_straight_line(make_grid):
    grid = make_grid(FIELD)
    points, _ = smooth(grid, search(grid), 'converge')
    assert points == [(2, 1), (15, 28)]


def test_modes_shorten_path_monotonically(make_grid):
    grid = make_grid(OBSTACLES)
    cells = search(grid)
    results = {mode: smooth(grid, cells, mode)[0] for mode in ('off', 'single', 'converge')}
    lengths = [path_length(results[mode]) for mode in ('off', 'single', 'converge')]
    turns = [count_turns(results[mode]) for mode in ('off', 'single', 'converge')]
    assert lengths[0] > lengths[1] >= lengths[2]
    assert turns[0] > turns[1] >= turns[2]


def test_converged_path_does_not_change(make_grid):
    grid = make_grid(OBSTACLES)
    cells, _ = smooth(grid, search(grid), 'converge')
    assert merge_collinear(smoothing_pass(grid, cells)) == cells


def test_smoothed_path_avoids_obstacles(make_grid):
    grid = make_grid(OBSTACLES)
    cells, _ = smooth(grid, search(grid), 'converge')
    assert all(segment_is_free(grid, a, b) for a, b in zip(cells, cells[1:]))


def test_single_mode_runs_one_pass(make_grid):
    grid = make_grid(OBSTACLES)
    assert smooth(grid, search(grid), 'single')[1] == 1


def test_smoothing_does_not_enter_unknown_area(make_grid):
    grid = make_grid('...\n.??\n.??')
    cells = [(2, 0), (0, 0), (0, 2)]
    assert smooth(grid, cells, 'converge')[0] == cells


def test_unknown_mode_is_rejected(make_grid):
    with pytest.raises(ValueError):
        smooth(make_grid(FIELD), [(0, 0), (1, 1)], 'twice')
