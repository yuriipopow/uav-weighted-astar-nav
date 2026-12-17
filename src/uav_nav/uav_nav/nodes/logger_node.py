from dataclasses import asdict
import csv
import json
from pathlib import Path

from geometry_msgs.msg import PointStamped
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from uav_nav_interfaces.msg import (
    FollowerReport, MissionStatus, PlanReport, SafetyReport, WaypointReport)

from uav_nav.core.metrics import MissionMetrics, PlanRecord
from uav_nav.nodes import common

TELEMETRY_FIELDS = (
    'time', 'state', 'waypoint', 'x', 'y', 'z', 'speed', 'commanded_speed', 'min_range')
PLAN_STATES = {
    PlanReport.READY: 'READY', PlanReport.BLOCKED: 'BLOCKED', PlanReport.NOT_FOUND: 'NOT_FOUND'}


class LoggerNode(Node):

    def __init__(self):
        super().__init__('mission_logger')
        p = common.declare(
            self, output_dir='results/last', run_name='run', rate=10.0, airborne_altitude=0.5)
        self._p = p
        self._dir = Path(p['output_dir'])
        self._dir.mkdir(parents=True, exist_ok=True)
        self._telemetry_file = open(self._dir / 'telemetry.csv', 'w', newline='')
        self._telemetry = csv.DictWriter(self._telemetry_file, TELEMETRY_FIELDS)
        self._telemetry.writeheader()
        self._events = open(self._dir / 'events.jsonl', 'w')
        self._metrics = MissionMetrics()
        self._state = None
        self._waypoint = 0
        self._position = None
        self._speed = 0.0
        self._commanded = 0.0
        self._min_range = float('inf')
        self._map = None
        self._saved = False

        self.create_subscription(
            Odometry, '/odometry', self._on_odometry, qos_profile_sensor_data)
        self.create_subscription(MissionStatus, 'mission/status', self._on_status, 10)
        self.create_subscription(PlanReport, 'planner/report', self._on_plan, 10)
        self.create_subscription(WaypointReport, 'mission/waypoint', self._on_waypoint, 10)
        self.create_subscription(SafetyReport, 'safety/report', self._on_safety, 10)
        self.create_subscription(FollowerReport, 'follower/report', self._on_follower, 10)
        self.create_subscription(
            PointStamped, 'scenario/obstacle', self._on_obstacle, common.LATCHED)
        self.create_subscription(OccupancyGrid, '/map', self._on_map, common.LATCHED)
        self.create_timer(1.0 / p['rate'], self._tick)

    def _now(self):
        return common.now_seconds(self)

    def _event(self, kind, **data):
        record = {'time': round(self._now(), 3), 'event': kind, **data}
        self._events.write(json.dumps(record, ensure_ascii=False) + '\n')
        self._events.flush()

    def _airborne(self):
        if self._position is None:
            return False
        return self._position[2] > self._p['airborne_altitude']

    def _on_odometry(self, msg):
        p = msg.pose.pose.position
        self._position = (p.x, p.y, p.z)
        self._speed = common.horizontal_speed(msg)
        if self._airborne() and not self._saved:
            self._metrics.position((p.x, p.y))

    def _on_safety(self, msg):
        self._min_range = msg.min_range
        if self._airborne() and not self._saved:
            self._metrics.range(msg.min_range)

    def _on_follower(self, msg):
        self._commanded = msg.commanded_speed

    def _on_map(self, msg):
        self._map = msg

    def _on_obstacle(self, msg):
        self._event('obstacle', x=msg.point.x, y=msg.point.y)

    def _on_status(self, msg):
        self._waypoint = msg.waypoint
        if msg.state != self._state:
            self._state = msg.state
            self._event('state', state=msg.state, detail=msg.detail, waypoint=msg.waypoint)
            if msg.state == 'TAKEOFF':
                self._metrics.takeoff_time = self._now()
        if msg.finished and not self._saved:
            self._saved = True
            self._metrics.landing_time = self._now()
            self._metrics.success = (
                msg.state == 'COMPLETED'
                and len(self._metrics.waypoints) == msg.waypoint_count)
            self._save(msg)

    def _on_plan(self, msg):
        self._event(
            'plan', state=PLAN_STATES[msg.state], request=msg.request, waypoint=msg.waypoint,
            reason=msg.reason, planning_ms=msg.planning_time_ms, expanded=msg.expanded_cells,
            raw_length=msg.raw_length, length=msg.length, turns=msg.turns,
            path=common.from_path(msg.path))
        if msg.state == PlanReport.READY:
            self._metrics.plan(PlanRecord(
                time=self._now(), request=msg.request, waypoint=msg.waypoint,
                planning_ms=msg.planning_time_ms, expanded=msg.expanded_cells,
                raw_length=msg.raw_length, length=msg.length,
                straight_moves=msg.straight_moves, diagonal_moves=msg.diagonal_moves,
                turns=msg.turns, smoothing_passes=msg.smoothing_passes))

    def _on_waypoint(self, msg):
        target = (msg.target.x, msg.target.y)
        actual = (msg.actual.x, msg.actual.y)
        self._metrics.waypoint(msg.waypoint, target, actual, msg.error, self._now())
        self._event('waypoint', index=msg.waypoint, target=target, actual=actual,
                    error=msg.error)

    def _tick(self):
        if self._position is None or self._state is None or self._saved:
            return
        x, y, z = self._position
        self._telemetry.writerow({
            'time': round(self._now(), 4),
            'state': self._state,
            'waypoint': self._waypoint,
            'x': round(x, 4),
            'y': round(y, 4),
            'z': round(z, 4),
            'speed': round(self._speed, 4),
            'commanded_speed': round(self._commanded, 4),
            'min_range': round(self._min_range, 4)})

    def _save(self, status):
        self._telemetry_file.flush()
        summary = {
            'run': self._p['run_name'], 'final_state': status.state, 'detail': status.detail,
            **self._metrics.summary(),
            'waypoints': self._metrics.waypoints,
            'plans_detail': [asdict(plan) for plan in self._metrics.plans],
        }
        if self._map is not None:
            info = self._map.info
            np.savez_compressed(
                self._dir / 'map.npz',
                data=np.array(self._map.data, dtype=np.int8).reshape(info.height, info.width),
                resolution=info.resolution,
                origin=(info.origin.position.x, info.origin.position.y))
        path = self._dir / 'summary.json'
        path.write_text(json.dumps(summary, ensure_ascii=False, indent=2))
        self.get_logger().info(
            f"Місію завершено: {status.state}; час {summary['mission_time_s'] or 0:.1f} с, "
            f"шлях {summary['travelled_m']:.2f} м; показники збережено в {path}")

    def destroy_node(self):
        self._telemetry_file.close()
        self._events.close()
        super().destroy_node()


def main():
    common.run_node(LoggerNode)
