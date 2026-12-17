from dataclasses import dataclass
import math

from uav_nav.core import geometry


@dataclass
class TrackingSettings:
    max_speed: float = 0.5
    min_speed: float = 0.12
    approach_gain: float = 0.6
    corner_gain: float = 0.8
    lookahead: float = 0.4
    acceleration: float = 0.5
    stop_distance: float = 0.4
    slowdown_distance: float = 0.9


@dataclass
class VelocityCommand:
    vx: float = 0.0
    vy: float = 0.0
    obstacle_stop: bool = False

    @property
    def speed(self):
        return math.hypot(self.vx, self.vy)


class PathTracker:

    def __init__(self, settings):
        self._settings = settings
        self._points = []
        self._segment = 0
        self._speed = 0.0

    @property
    def has_path(self):
        return len(self._points) >= 2

    def set_path(self, points):
        self._points = [tuple(p) for p in points]
        self._segment = 0
        self._speed = 0.0

    def clear(self):
        self.set_path([])

    def remaining(self, position):
        if not self.has_path:
            return 0.0
        projection = self._project(position)
        return geometry.path_length([projection] + self._points[self._segment + 1:])

    def command(self, position, dt, clearance_ahead=None):
        if not self.has_path:
            return VelocityCommand()

        projection = self._project(position)
        target = self._point_ahead(projection, self._settings.lookahead)
        dx = target[0] - position[0]
        dy = target[1] - position[1]
        distance = math.hypot(dx, dy)
        if distance < 1e-6:
            self._speed = 0.0
            return VelocityCommand()

        limit = self._speed_limit(position, projection)
        if clearance_ahead is not None:
            ahead = clearance_ahead(math.atan2(dy, dx))
            if ahead <= self._settings.stop_distance:
                self._speed = 0.0
                return VelocityCommand(obstacle_stop=True)
            limit = min(limit, self._obstacle_limit(ahead))

        self._speed = min(limit, self._speed + self._settings.acceleration * dt)
        return VelocityCommand(self._speed * dx / distance, self._speed * dy / distance)

    def _project(self, position):
        best = None
        best_distance = math.inf
        best_segment = self._segment
        last = min(self._segment + 2, len(self._points) - 1)
        for i in range(self._segment, last):
            projection, t = geometry.project_on_segment(
                position, self._points[i], self._points[i + 1])
            distance = geometry.distance(position, projection)
            closer = distance < best_distance - 1e-9
            same_distance = distance <= best_distance + 1e-9
            if closer or (same_distance and t > 0.0):
                best = projection
                best_distance = distance
                best_segment = i
        self._segment = best_segment
        return best

    def _point_ahead(self, start, length):
        current = start
        for point in self._points[self._segment + 1:]:
            step = geometry.distance(current, point)
            if step >= length:
                ratio = length / step
                x = current[0] + ratio * (point[0] - current[0])
                y = current[1] + ratio * (point[1] - current[1])
                return x, y
            length -= step
            current = point
        return current

    def _speed_limit(self, position, projection):
        s = self._settings
        to_goal = geometry.distance(position, self._points[-1])
        limit = min(s.max_speed, s.approach_gain * to_goal)
        corner = self._segment + 1
        if corner < len(self._points) - 1:
            angle = geometry.turn_angle(
                self._points[corner - 1], self._points[corner], self._points[corner + 1])
            corner_speed = s.max_speed * math.cos(angle / 2.0) ** 2
            to_corner = geometry.distance(projection, self._points[corner])
            limit = min(limit, corner_speed + s.corner_gain * to_corner)
        return max(s.min_speed, limit)

    def _obstacle_limit(self, ahead):
        s = self._settings
        if ahead >= s.slowdown_distance:
            return s.max_speed
        ratio = (ahead - s.stop_distance) / (s.slowdown_distance - s.stop_distance)
        return max(s.min_speed, s.max_speed * ratio)


def altitude_command(altitude, target, gain, limit):
    speed = gain * (target - altitude)
    return max(-limit, min(limit, speed))
