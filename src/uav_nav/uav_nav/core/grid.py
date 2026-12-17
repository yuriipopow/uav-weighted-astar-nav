from dataclasses import dataclass
import math

import numpy as np
from scipy import ndimage

UNKNOWN = -1
FREE = 0
OCCUPIED = 100


@dataclass
class GridGeometry:
    resolution: float
    origin_x: float
    origin_y: float
    width: int
    height: int

    def world_to_cell(self, x, y):
        col = math.floor((x - self.origin_x) / self.resolution)
        row = math.floor((y - self.origin_y) / self.resolution)
        return row, col

    def cell_to_world(self, row, col):
        x = self.origin_x + (col + 0.5) * self.resolution
        y = self.origin_y + (row + 0.5) * self.resolution
        return x, y

    def contains(self, row, col):
        return 0 <= row < self.height and 0 <= col < self.width


class OccupancyMap:

    def __init__(self, data, geometry):
        self.data = np.asarray(data, dtype=np.int8).reshape(geometry.height, geometry.width)
        self.geometry = geometry

    @classmethod
    def filled(cls, geometry, value=FREE):
        data = np.full((geometry.height, geometry.width), value, dtype=np.int8)
        return cls(data, geometry)

    def expanded_to(self, points, margin):
        g = self.geometry
        res = g.resolution
        min_x = min(p[0] for p in points) - margin
        max_x = max(p[0] for p in points) + margin
        min_y = min(p[1] for p in points) - margin
        max_y = max(p[1] for p in points) + margin

        left = max(0, math.ceil((g.origin_x - min_x) / res))
        right = max(0, math.ceil((max_x - (g.origin_x + g.width * res)) / res))
        bottom = max(0, math.ceil((g.origin_y - min_y) / res))
        top = max(0, math.ceil((max_y - (g.origin_y + g.height * res)) / res))

        data = np.pad(self.data, ((bottom, top), (left, right)), constant_values=UNKNOWN)
        height, width = data.shape
        geometry = GridGeometry(
            res, g.origin_x - left * res, g.origin_y - bottom * res, width, height)
        return OccupancyMap(data, geometry)

    def mark_points(self, points, value=OCCUPIED):
        for x, y in points:
            row, col = self.geometry.world_to_cell(x, y)
            if self.geometry.contains(row, col):
                self.data[row, col] = value


class PlanningGrid:

    def __init__(self, occupancy, clearance, occupied_threshold=65, unknown_penalty=2.0):
        self.geometry = occupancy.geometry
        self.unknown_penalty = unknown_penalty
        self.unknown = occupancy.data == UNKNOWN
        self.occupied = occupancy.data >= occupied_threshold
        if self.occupied.any():
            distance_in_cells = ndimage.distance_transform_edt(~self.occupied)
            self.distance = distance_in_cells * self.geometry.resolution
        else:
            self.distance = np.full(self.occupied.shape, np.inf)
        self.blocked = self.distance < clearance

    def is_free(self, row, col):
        return self.geometry.contains(row, col) and not self.blocked[row, col]

    def cell_cost(self, row, col):
        if self.unknown[row, col]:
            return 1.0 + self.unknown_penalty
        return 1.0

    def nearest_free(self, cell, max_distance):
        if self.is_free(*cell):
            return cell
        if not self.geometry.contains(*cell):
            return None
        row0, col0 = cell
        radius = int(max_distance / self.geometry.resolution)
        best = None
        best_squared = radius ** 2 + 1
        for row in range(row0 - radius, row0 + radius + 1):
            for col in range(col0 - radius, col0 + radius + 1):
                squared = (row - row0) ** 2 + (col - col0) ** 2
                if squared < best_squared and self.is_free(row, col):
                    best = (row, col)
                    best_squared = squared
        return best


def cells_on_segment(start, goal):
    row, col = start
    d_row = abs(goal[0] - row)
    d_col = abs(goal[1] - col)
    step_row = 1 if goal[0] >= row else -1
    step_col = 1 if goal[1] >= col else -1

    cells = [(row, col)]
    i_row = 0
    i_col = 0
    while i_row < d_row or i_col < d_col:
        decision = (1 + 2 * i_col) * d_row - (1 + 2 * i_row) * d_col
        if decision == 0:
            cells.append((row + step_row, col))
            cells.append((row, col + step_col))
        if decision >= 0:
            row += step_row
            i_row += 1
        if decision <= 0:
            col += step_col
            i_col += 1
        cells.append((row, col))
    return cells


def segment_is_free(grid, start, goal, allow_unknown=True):
    for row, col in cells_on_segment(start, goal):
        if not grid.is_free(row, col):
            return False
        if not allow_unknown and grid.unknown[row, col]:
            return False
    return True
