from dataclasses import dataclass, field
import math
import time

from uav_nav.core import geometry, smoothing
from uav_nav.core.grid import cells_on_segment, PlanningGrid


@dataclass
class PlanningSettings:
    clearance: float = 0.5
    smoothing_mode: str = smoothing.CONVERGE
    unknown_penalty: float = 2.0
    occupied_threshold: int = 65
    map_margin: float = 1.0
    escape_distance: float = 0.6
    blocked_tolerance: float = 0.1


@dataclass
class Plan:
    points: list = field(default_factory=list)
    raw_points: list = field(default_factory=list)
    reason: str = ''
    expanded: int = 0
    time_ms: float = 0.0
    straight_moves: int = 0
    diagonal_moves: int = 0
    smoothing_passes: int = 0

    @property
    def found(self):
        return len(self.points) > 0

    @property
    def length(self):
        return geometry.path_length(self.points)

    @property
    def raw_length(self):
        return geometry.path_length(self.raw_points)

    @property
    def turns(self):
        return geometry.count_turns(self.points)


class RoutePlanningService:

    def __init__(self, planner, settings):
        self._planner = planner
        self._settings = settings

    def make_grid(self, occupancy):
        s = self._settings
        return PlanningGrid(occupancy, s.clearance, s.occupied_threshold, s.unknown_penalty)

    def plan(self, occupancy, start, goal):
        began = time.perf_counter()
        plan = self._build(occupancy, start, goal)
        plan.time_ms = (time.perf_counter() - began) * 1000.0
        return plan

    def _build(self, occupancy, start, goal):
        s = self._settings
        grid = self.make_grid(occupancy.expanded_to([start, goal], s.map_margin))
        g = grid.geometry

        goal_cell = g.world_to_cell(*goal)
        if not grid.is_free(*goal_cell):
            return Plan(reason='Ціль розташована ближче до перешкоди, ніж безпечний відступ')
        drone_cell = g.world_to_cell(*start)
        start_cell = grid.nearest_free(drone_cell, s.escape_distance)
        if start_cell is None:
            return Plan(reason='Поблизу дрона немає вільних клітин')

        result = self._planner.search(grid, start_cell, goal_cell)
        if not result.found:
            return Plan(reason='Шлях до цілі не знайдено', expanded=result.expanded)
        cells, passes = smoothing.smooth(grid, result.cells, s.smoothing_mode)
        straight, diagonal = geometry.count_moves(result.cells)

        points = [g.cell_to_world(*cell) for cell in cells]
        points[-1] = tuple(goal)
        if len(points) == 1 or start_cell != drone_cell:
            points.insert(0, tuple(start))
        else:
            points[0] = tuple(start)

        return Plan(
            points=points,
            raw_points=[g.cell_to_world(*cell) for cell in result.cells],
            expanded=result.expanded,
            straight_moves=straight,
            diagonal_moves=diagonal,
            smoothing_passes=passes)

    def first_conflict(self, occupancy, points, position):
        s = self._settings
        grid = self.make_grid(occupancy.expanded_to(points, s.map_margin))
        g = grid.geometry
        limit = s.clearance - s.blocked_tolerance
        for a, b in remaining_segments(points, position):
            for cell in cells_on_segment(g.world_to_cell(*a), g.world_to_cell(*b)):
                point = g.cell_to_world(*cell)
                too_close = grid.distance[cell] < limit
                if too_close and geometry.distance(point, position) > s.escape_distance:
                    return point
        return None


def remaining_segments(points, position):
    best_index = 0
    best_distance = math.inf
    start = points[0]
    for i in range(len(points) - 1):
        projection, _ = geometry.project_on_segment(position, points[i], points[i + 1])
        distance = geometry.distance(projection, position)
        if distance <= best_distance:
            best_index = i
            best_distance = distance
            start = projection
    rest = [start] + list(points[best_index + 1:])
    return list(zip(rest, rest[1:]))
