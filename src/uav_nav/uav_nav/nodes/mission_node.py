from dataclasses import asdict

from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool
from uav_nav_interfaces.msg import (
    FollowerReport, MissionStatus, PlanReport, RouteRequest, SafetyReport, WaypointReport)

from uav_nav.core import mission
from uav_nav.core.route import absolute_route, parse_offsets
from uav_nav.nodes import common
from uav_nav.nodes.autopilot import AutopilotClient

PLAN_STATES = {
    PlanReport.READY: mission.PlanState.READY,
    PlanReport.BLOCKED: mission.PlanState.BLOCKED,
    PlanReport.NOT_FOUND: mission.PlanState.NOT_FOUND,
}


class MissionNode(Node):

    def __init__(self):
        super().__init__('mission_manager')
        defaults = asdict(mission.MissionSettings())
        settings = mission.MissionSettings(**common.declare(self, **defaults))
        p = common.declare(
            self, route=[5.8, -1.1, 8.2, -0.1, 7.0, 1.4, 5.2, 0.5, 4.0, -0.4],
            autopilot_prefix='/ap', rate=10.0)
        offsets = parse_offsets(p['route'])
        self._machine = mission.MissionMachine(
            settings, lambda start: absolute_route(start, offsets))
        self._waypoint_count = len(offsets)
        self._autopilot = AutopilotClient(self, p['autopilot_prefix'])
        self._pose = common.PoseSource(self)
        self._altimeter = common.Altimeter()
        self._speed = 0.0
        self._plan = None
        self._safety = None
        self._obstacle_stop = False
        self._scenario_ready = False
        self._last_prearm = None
        self._last_state = None

        self.create_subscription(
            Odometry, '/odometry', self._on_odometry, qos_profile_sensor_data)
        self.create_subscription(PlanReport, 'planner/report', self._on_plan, 10)
        self.create_subscription(SafetyReport, 'safety/report', self._on_safety, 10)
        self.create_subscription(FollowerReport, 'follower/report', self._on_follower, 10)
        self.create_subscription(
            Bool, 'scenario/ready', self._on_scenario, common.LATCHED)
        self._request_pub = self.create_publisher(
            RouteRequest, 'mission/route_request', common.LATCHED)
        self._status_pub = self.create_publisher(MissionStatus, 'mission/status', 10)
        self._waypoint_pub = self.create_publisher(WaypointReport, 'mission/waypoint', 10)
        self.create_timer(1.0 / p['rate'], self._tick)

    def _on_odometry(self, msg):
        self._speed = common.horizontal_speed(msg)
        self._altimeter.update(msg)

    def _on_plan(self, msg):
        self._plan = msg

    def _on_safety(self, msg):
        self._safety = msg

    def _on_follower(self, msg):
        self._obstacle_stop = msg.obstacle_stop and msg.request == self._machine.request

    def _on_scenario(self, msg):
        self._scenario_ready = msg.data

    def _readiness(self, pose):
        if self._machine.state != mission.State.WAIT_READY:
            return True, ''
        missing = self._autopilot.missing_services()
        if missing:
            return False, 'Очікування сервісів: ' + ', '.join(missing)
        if pose is None or self._safety is None or self._altimeter.altitude is None:
            return False, 'Очікування положення дрона'
        if not self._safety.safe:
            return False, self._safety.reason
        if not self._scenario_ready:
            return False, 'Очікування сценарію'
        now = common.now_seconds(self)
        if self._last_prearm is None or now - self._last_prearm > 1.0:
            self._last_prearm = now
            self._autopilot.check_prearm()
        if not self._autopilot.prearm_ok:
            return False, 'Автопілот ще не пройшов передпольотний контроль'
        return True, ''

    def _inputs(self):
        pose = self._pose.latest()
        ready, reason = self._readiness(pose)
        inputs = mission.Inputs(
            now=common.now_seconds(self),
            ready=ready,
            not_ready_reason=reason,
            safe=False,
            armed=self._autopilot.armed,
            mode=self._autopilot.mode,
            speed=self._speed,
            obstacle_stop=self._obstacle_stop)
        if pose is not None:
            inputs.position = pose.xy
        if self._altimeter.altitude is not None:
            inputs.altitude = self._altimeter.altitude
        if self._safety is not None:
            inputs.safe = self._safety.safe
            inputs.unsafe_reason = self._safety.reason
        if self._plan is not None:
            inputs.plan_state = PLAN_STATES[self._plan.state]
            inputs.plan_request = self._plan.request
            inputs.plan_reason = self._plan.reason
        return inputs

    def _execute(self, action):
        if isinstance(action, mission.SetMode):
            self._autopilot.set_mode(action.mode)
        elif isinstance(action, mission.Arm):
            self._autopilot.arm()
        elif isinstance(action, mission.Takeoff):
            self._autopilot.takeoff(action.altitude)
        elif isinstance(action, mission.RequestPlan):
            self._publish_request(action)
        elif isinstance(action, mission.CancelRoute):
            self._publish_cancel()
        elif isinstance(action, mission.WaypointReached):
            self._publish_waypoint(action)

    def _tick(self):
        if self._machine.finished:
            self._publish_status()
            return
        for action in self._machine.step(self._inputs()):
            self._execute(action)
        text = self._machine.state.value
        if self._machine.detail:
            text += f' ({self._machine.detail})'
        if text != self._last_state:
            self._last_state = text
            self.get_logger().info(f'Стан місії: {text}')
        self._publish_status()

    def _header(self, msg):
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        return msg

    def _publish_request(self, action):
        self._obstacle_stop = False
        self._request_pub.publish(self._header(RouteRequest(
            active=True, request=action.request, waypoint=action.waypoint,
            target=common.to_point(action.target))))

    def _publish_cancel(self):
        self._request_pub.publish(self._header(RouteRequest(
            active=False, request=self._machine.request, waypoint=self._machine.waypoint)))

    def _publish_waypoint(self, action):
        self.get_logger().info(
            f'Точку {action.waypoint + 1} досягнуто, похибка {action.error:.3f} м')
        self._waypoint_pub.publish(self._header(WaypointReport(
            waypoint=action.waypoint, target=common.to_point(action.target),
            actual=common.to_point(action.actual), error=action.error)))

    def _publish_status(self):
        m = self._machine
        self._status_pub.publish(self._header(MissionStatus(
            state=m.state.value, detail=m.detail, waypoint=m.waypoint,
            waypoint_count=self._waypoint_count, request=m.request,
            route_active=m.state in mission.ROUTE_STATES, finished=m.finished)))


def main():
    common.run_node(MissionNode)
