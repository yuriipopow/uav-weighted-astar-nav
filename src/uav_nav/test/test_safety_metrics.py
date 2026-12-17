import math

import pytest

from uav_nav.core.metrics import MissionMetrics, PlanRecord
from uav_nav.core.safety import SafetyEvaluator, SafetySettings

SOURCES = ('odometry', 'scan', 'map', 'tf', 'autopilot')


@pytest.fixture
def evaluator():
    item = SafetyEvaluator(SafetySettings())
    for source in SOURCES:
        item.data_received(source, 10.0)
    return item


def test_fresh_data_is_safe(evaluator):
    assert evaluator.evaluate(10.5) == (True, '')


def test_no_data_at_start():
    safe, reason = SafetyEvaluator(SafetySettings()).evaluate(0.0)
    assert not safe
    assert all(source in reason for source in SOURCES)


def test_each_source_has_own_timeout(evaluator):
    assert evaluator.missing_sources(11.0) == []
    assert evaluator.missing_sources(11.5) == ['odometry', 'scan', 'tf']
    assert evaluator.missing_sources(13.5) == ['odometry', 'scan', 'tf', 'autopilot']
    assert evaluator.missing_sources(15.5) == list(SOURCES)


def test_critical_distance_needs_several_scans(evaluator):
    for _ in range(2):
        evaluator.range_received(0.2)
    assert evaluator.evaluate(10.0)[0]
    evaluator.range_received(0.2)
    safe, reason = evaluator.evaluate(10.0)
    assert not safe and 'Критична' in reason


def test_single_good_scan_resets_counter(evaluator):
    for value in (0.2, 0.2, 1.0, 0.2, 0.2):
        evaluator.range_received(value)
    assert evaluator.evaluate(10.0)[0]


def record(waypoint, length, request=1):
    return PlanRecord(
        time=0.0, request=request, waypoint=waypoint, planning_ms=10.0, expanded=100,
        raw_length=length + 1, length=length, straight_moves=5, diagonal_moves=3, turns=2,
        smoothing_passes=1)


def test_metrics_summary():
    metrics = MissionMetrics(takeoff_time=5.0, landing_time=65.0, success=True)
    for point in [(0, 0), (3, 4), (3, 5)]:
        metrics.position(point)
    for value in (2.0, 0.6, 0.9):
        metrics.range(value)
    for item in (record(0, 5.0), record(0, 4.0, 2), record(1, 2.0, 3)):
        metrics.plan(item)
    metrics.waypoint(0, (0, 0), (0, 0.1), 0.1, 20.0)
    metrics.waypoint(1, (1, 0), (1, 0.2), 0.2, 30.0)
    summary = metrics.summary()
    assert summary['travelled_m'] == 6
    assert summary['planned_length_m'] == 7
    assert summary['replans'] == 1
    assert summary['planning_time_ms'] == 30 and summary['expanded_cells'] == 300
    assert summary['turns'] == 4
    assert summary['mission_time_s'] == 60
    assert summary['min_range_m'] == 0.6
    assert summary['waypoint_error_mean_m'] == pytest.approx(0.15)
    assert summary['waypoint_error_max_m'] == 0.2


def test_empty_metrics():
    summary = MissionMetrics().summary()
    assert summary['replans'] == 0
    assert summary['mission_time_s'] is None
    assert summary['min_range_m'] is None and summary['waypoint_error_max_m'] is None
    assert math.isinf(MissionMetrics().min_range)
