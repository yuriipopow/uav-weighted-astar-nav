from dataclasses import dataclass, field

from uav_nav.core import geometry


@dataclass
class PlanRecord:
    time: float
    request: int
    waypoint: int
    planning_ms: float
    expanded: int
    raw_length: float
    length: float
    straight_moves: int
    diagonal_moves: int
    turns: int
    smoothing_passes: int


@dataclass
class MissionMetrics:
    travelled: float = 0.0
    min_range: float = float('inf')
    plans: list = field(default_factory=list)
    waypoints: list = field(default_factory=list)
    takeoff_time: float = None
    landing_time: float = None
    success: bool = False
    _last_position: tuple = None

    def position(self, position):
        if self._last_position is not None:
            self.travelled += geometry.distance(self._last_position, position)
        self._last_position = position

    def range(self, value):
        self.min_range = min(self.min_range, value)

    def plan(self, record):
        self.plans.append(record)

    def waypoint(self, index, target, actual, error, time):
        self.waypoints.append({
            'index': index, 'target': target, 'actual': actual, 'error': error, 'time': time})

    def initial_plans(self):
        first = {}
        for plan in self.plans:
            if plan.waypoint not in first:
                first[plan.waypoint] = plan
        return list(first.values())

    @property
    def replans(self):
        return len(self.plans) - len(self.initial_plans())

    @property
    def duration(self):
        if self.takeoff_time is None or self.landing_time is None:
            return None
        return self.landing_time - self.takeoff_time

    def summary(self):
        initial = self.initial_plans()
        planning_time = sum(p.planning_ms for p in self.plans)
        summary = {
            'success': self.success,
            'waypoints_reached': len(self.waypoints),
            'planned_length_m': sum(p.length for p in initial),
            'raw_length_m': sum(p.raw_length for p in initial),
            'travelled_m': self.travelled,
            'planning_time_ms': planning_time,
            'planning_time_mean_ms': None,
            'expanded_cells': sum(p.expanded for p in self.plans),
            'plans': len(self.plans),
            'replans': self.replans,
            'straight_moves': sum(p.straight_moves for p in initial),
            'diagonal_moves': sum(p.diagonal_moves for p in initial),
            'turns': sum(p.turns for p in initial),
            'mission_time_s': self.duration,
            'min_range_m': None,
            'waypoint_error_mean_m': None,
            'waypoint_error_max_m': None,
        }
        if self.plans:
            summary['planning_time_mean_ms'] = planning_time / len(self.plans)
        if self.min_range != float('inf'):
            summary['min_range_m'] = self.min_range
        if self.waypoints:
            errors = [w['error'] for w in self.waypoints]
            summary['waypoint_error_mean_m'] = sum(errors) / len(errors)
            summary['waypoint_error_max_m'] = max(errors)
        return summary
