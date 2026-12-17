from dataclasses import dataclass, field
import heapq
import math

SQRT2 = math.sqrt(2.0)
STRAIGHT_MOVES = [(0, 1), (0, -1), (1, 0), (-1, 0)]
DIAGONAL_MOVES = [(1, 1), (1, -1), (-1, 1), (-1, -1)]


@dataclass
class SearchResult:
    cells: list = field(default_factory=list)
    cost: float = math.inf
    expanded: int = 0

    @property
    def found(self):
        return len(self.cells) > 0


def manhattan(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def diagonal(a, b):
    d_row = abs(a[0] - b[0])
    d_col = abs(a[1] - b[1])
    return d_row + d_col + (SQRT2 - 2.0) * min(d_row, d_col)


def euclidean(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def zero(a, b):
    return 0.0


HEURISTICS = {
    'manhattan': manhattan,
    'diagonal': diagonal,
    'euclidean': euclidean,
    'none': zero,
}


class Planner:

    def search(self, grid, start, goal):
        raise NotImplementedError


class BestFirstPlanner(Planner):

    def __init__(self, heuristic='diagonal', connectivity=8, weight=1.5):
        if heuristic not in HEURISTICS:
            raise ValueError(f'Невідома евристика: {heuristic}')
        if connectivity not in (4, 8):
            raise ValueError('Модель сусідства має бути 4 або 8')
        if weight < 0:
            raise ValueError("Вага евристики не може бути від'ємною")
        self._heuristic = HEURISTICS[heuristic]
        self._connectivity = connectivity
        self._weight = weight

    def _neighbours(self, grid, cell):
        row, col = cell
        result = []
        for d_row, d_col in STRAIGHT_MOVES:
            if grid.is_free(row + d_row, col + d_col):
                result.append(((row + d_row, col + d_col), 1.0))
        if self._connectivity == 8:
            for d_row, d_col in DIAGONAL_MOVES:
                target_free = grid.is_free(row + d_row, col + d_col)
                sides_free = grid.is_free(row + d_row, col) and grid.is_free(row, col + d_col)
                if target_free and sides_free:
                    result.append(((row + d_row, col + d_col), SQRT2))
        return result

    def search(self, grid, start, goal):
        if not grid.is_free(*start) or not grid.is_free(*goal):
            return SearchResult()

        g_cost = {start: 0.0}
        parent = {start: None}
        closed = set()
        h = self._weight * self._heuristic(start, goal)
        queue = [(h, h, start)]

        while queue:
            _, _, cell = heapq.heappop(queue)
            if cell in closed:
                continue
            closed.add(cell)
            if cell == goal:
                cells = self._restore_path(parent, goal)
                return SearchResult(cells, g_cost[goal], len(closed))

            for neighbour, move in self._neighbours(grid, cell):
                if neighbour in closed:
                    continue
                cost = g_cost[cell] + move * grid.cell_cost(*neighbour)
                if neighbour not in g_cost or cost < g_cost[neighbour]:
                    g_cost[neighbour] = cost
                    parent[neighbour] = cell
                    h = self._weight * self._heuristic(neighbour, goal)
                    heapq.heappush(queue, (cost + h, h, neighbour))

        return SearchResult(expanded=len(closed))

    def _restore_path(self, parent, goal):
        cells = []
        cell = goal
        while cell is not None:
            cells.append(cell)
            cell = parent[cell]
        cells.reverse()
        return cells


PRESETS = {
    'A': {'heuristic': 'manhattan', 'connectivity': 4, 'weight': 1.0},
    'B': {'heuristic': 'diagonal', 'connectivity': 8, 'weight': 1.0},
    'C': {'heuristic': 'diagonal', 'connectivity': 8, 'weight': 1.5},
    'D': {'heuristic': 'none', 'connectivity': 8, 'weight': 0.0},
}


def create_planner(code):
    if code not in PRESETS:
        raise ValueError(f'Невідомий код алгоритму: {code}')
    return BestFirstPlanner(**PRESETS[code])
