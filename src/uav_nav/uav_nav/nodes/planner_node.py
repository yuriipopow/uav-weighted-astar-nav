from nav_msgs.msg import OccupancyGrid, Path
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from uav_nav_interfaces.msg import PlanReport, RouteRequest

from uav_nav.core.grid import GridGeometry, OCCUPIED, OccupancyMap, UNKNOWN
from uav_nav.core.planners import create_planner
from uav_nav.core.route_planning import PlanningSettings, RoutePlanningService
from uav_nav.nodes import common


class PlannerNode(Node):

    def __init__(self):
        super().__init__('planner')
        p = common.declare(
            self, algorithm='C', clearance=0.5, smoothing='converge', unknown_penalty=2.0,
            occupied_threshold=65, map_margin=1.0, escape_distance=0.6, blocked_tolerance=0.1,
            overlay_range=4.0, overlay_min_hits=2, check_rate=5.0, retry_interval=1.0)
        settings = PlanningSettings(
            clearance=p['clearance'],
            smoothing_mode=p['smoothing'],
            unknown_penalty=p['unknown_penalty'],
            occupied_threshold=p['occupied_threshold'],
            map_margin=p['map_margin'],
            escape_distance=p['escape_distance'],
            blocked_tolerance=p['blocked_tolerance'])
        self._service = RoutePlanningService(create_planner(p['algorithm']), settings)
        self._overlay_range = p['overlay_range']
        self._overlay_min_hits = p['overlay_min_hits']
        self._retry_interval = p['retry_interval']
        self._pose = common.PoseSource(self)
        self._map = None
        self._overlays = []
        self._request = None
        self._plan = None
        self._blocked = False
        self._last_attempt = None

        self.create_subscription(OccupancyGrid, '/map', self._on_map, common.LATCHED)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(
            RouteRequest, 'mission/route_request', self._on_request, common.LATCHED)
        self._report_pub = self.create_publisher(PlanReport, 'planner/report', 10)
        self._path_pub = self.create_publisher(Path, 'planner/path', common.LATCHED)
        self._raw_path_pub = self.create_publisher(Path, 'planner/raw_path', common.LATCHED)
        self._grid_pub = self.create_publisher(
            OccupancyGrid, 'planner/inflated_map', common.LATCHED)
        self.create_timer(1.0 / p['check_rate'], self._tick)

    def _on_map(self, msg):
        info = msg.info
        geometry = GridGeometry(
            info.resolution, info.origin.position.x, info.origin.position.y,
            info.width, info.height)
        self._map = OccupancyMap(np.array(msg.data, dtype=np.int8), geometry)

    def _on_scan(self, msg):
        pose = self._pose.latest(msg.header.frame_id)
        if pose is None:
            return
        points = common.scan_view(msg).to_points(
            pose.x, pose.y, pose.yaw, self._overlay_range)
        self._overlays.append(points)
        self._overlays = self._overlays[-3:]

    def _on_request(self, msg):
        self._plan = None
        self._blocked = False
        self._last_attempt = None
        if msg.active:
            self._request = msg
        else:
            self._request = None
            self._path_pub.publish(self._as_path([]))

    def _current_map(self):
        occupancy = OccupancyMap(self._map.data.copy(), self._map.geometry)
        hits = np.zeros(occupancy.data.shape, dtype=int)
        for points in self._overlays:
            scan = OccupancyMap.filled(occupancy.geometry)
            scan.mark_points(points, value=1)
            hits += scan.data
        occupancy.data[hits >= self._overlay_min_hits] = OCCUPIED
        return occupancy

    def _tick(self):
        if self._request is None or self._map is None:
            return
        pose = self._pose.latest()
        if pose is None:
            return
        if self._plan is None:
            now = common.now_seconds(self)
            if self._last_attempt is None or now - self._last_attempt >= self._retry_interval:
                self._last_attempt = now
                self._build(pose)
        elif not self._blocked:
            conflict = self._service.first_conflict(
                self._current_map(), self._plan.points, pose.xy)
            if conflict is not None:
                self._blocked = True
                x, y = conflict
                reason = f'Маршрут заблоковано біля точки ({x:.2f}; {y:.2f})'
                self._publish(PlanReport.BLOCKED, reason)

    def _build(self, pose):
        target = self._request.target
        occupancy = self._current_map()
        plan = self._service.plan(occupancy, pose.xy, (target.x, target.y))
        self._publish_grid(occupancy)
        if not plan.found:
            self._publish(PlanReport.NOT_FOUND, plan.reason, plan)
            return
        self._plan = plan
        self._path_pub.publish(self._as_path(plan.points))
        self._raw_path_pub.publish(self._as_path(plan.raw_points))
        self._publish(PlanReport.READY, '', plan)

    def _as_path(self, points):
        return common.to_path(points, self.get_clock().now().to_msg(), 'map', z=0.1)

    def _publish(self, state, reason, plan=None):
        msg = PlanReport()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.request = self._request.request
        msg.waypoint = self._request.waypoint
        msg.state = state
        msg.reason = reason
        if plan is not None:
            msg.planning_time_ms = plan.time_ms
            msg.expanded_cells = plan.expanded
            msg.raw_length = plan.raw_length
            msg.length = plan.length
            msg.straight_moves = plan.straight_moves
            msg.diagonal_moves = plan.diagonal_moves
            msg.turns = plan.turns
            msg.smoothing_passes = plan.smoothing_passes
            msg.path = self._as_path(plan.points)
        self._report_pub.publish(msg)
        text = reason
        if state == PlanReport.READY:
            text = (f'маршрут {msg.length:.2f} м, {msg.turns} поворотів, '
                    f'{msg.expanded_cells} клітин, {msg.planning_time_ms:.1f} мс')
        self.get_logger().info(f'запит {msg.request}, точка {msg.waypoint + 1}: {text}')

    def _publish_grid(self, occupancy):
        grid = self._service.make_grid(occupancy)
        data = np.zeros(grid.blocked.shape, dtype=np.int8)
        data[grid.unknown] = UNKNOWN
        data[grid.blocked] = 60
        data[grid.occupied] = OCCUPIED
        g = grid.geometry
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.info.resolution = g.resolution
        msg.info.width = g.width
        msg.info.height = g.height
        msg.info.origin.position.x = g.origin_x
        msg.info.origin.position.y = g.origin_y
        msg.info.origin.orientation.w = 1.0
        msg.data = data.ravel().tolist()
        self._grid_pub.publish(msg)


def main():
    common.run_node(PlannerNode)
