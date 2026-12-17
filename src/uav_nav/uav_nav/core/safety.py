from dataclasses import dataclass, field


def default_timeouts():
    return {'odometry': 1.0, 'scan': 1.0, 'map': 5.0, 'tf': 1.0, 'autopilot': 3.0}


@dataclass
class SafetySettings:
    critical_distance: float = 0.25
    critical_count: int = 3
    data_timeouts: dict = field(default_factory=default_timeouts)


class SafetyEvaluator:

    def __init__(self, settings):
        self._settings = settings
        self._last_seen = {}
        self._critical_scans = 0
        self.min_range = float('inf')

    def data_received(self, source, now):
        self._last_seen[source] = now

    def range_received(self, min_range):
        self.min_range = min_range
        if min_range < self._settings.critical_distance:
            self._critical_scans += 1
        else:
            self._critical_scans = 0

    def missing_sources(self, now):
        missing = []
        for source, timeout in self._settings.data_timeouts.items():
            if source not in self._last_seen or now - self._last_seen[source] > timeout:
                missing.append(source)
        return missing

    def evaluate(self, now):
        missing = self.missing_sources(now)
        if missing:
            return False, 'Немає актуальних даних: ' + ', '.join(missing)
        if self._critical_scans >= self._settings.critical_count:
            return False, f'Критична відстань до перешкоди: {self.min_range:.2f} м'
        return True, ''
