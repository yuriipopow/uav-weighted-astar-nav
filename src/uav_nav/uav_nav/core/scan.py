import math

import numpy as np


class ScanView:

    def __init__(self, ranges, angle_min, angle_increment, range_min, range_max):
        ranges = np.asarray(ranges, dtype=float)
        angles = angle_min + angle_increment * np.arange(len(ranges))
        valid = np.isfinite(ranges) & (ranges >= range_min) & (ranges < range_max)
        self.ranges = ranges[valid]
        self.angles = angles[valid]

    @property
    def min_range(self):
        if len(self.ranges) == 0:
            return math.inf
        return float(self.ranges.min())

    def sector_min(self, direction, half_width):
        difference = self.angles - direction
        difference = np.arctan2(np.sin(difference), np.cos(difference))
        selected = self.ranges[np.abs(difference) <= half_width]
        if len(selected) == 0:
            return math.inf
        return float(selected.min())

    def to_points(self, x, y, yaw, max_distance=math.inf):
        near = self.ranges <= max_distance
        ranges = self.ranges[near]
        angles = self.angles[near] + yaw
        xs = x + ranges * np.cos(angles)
        ys = y + ranges * np.sin(angles)
        return np.column_stack((xs, ys))


def yaw_from_quaternion(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
