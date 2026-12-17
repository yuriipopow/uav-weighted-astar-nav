from dataclasses import asdict

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from uav_nav_interfaces.msg import FollowerReport, MissionStatus, PlanReport, RouteRequest

from uav_nav.core.tracking import (
    altitude_command, PathTracker, TrackingSettings, VelocityCommand)
from uav_nav.nodes import common


class FollowerNode(Node):

    def __init__(self):
        super().__init__('path_follower')
        p = common.declare(
            self, command_topic='/ap/cmd_vel', rate=20.0, altitude=1.5, altitude_gain=0.8,
            max_vertical_speed=0.3, sector_half_width=0.6, scan_timeout=1.0)
        self._p = p
        tracking = common.declare(self, **asdict(TrackingSettings()))
        self._tracker = PathTracker(TrackingSettings(**tracking))
        self._pose = common.PoseSource(self)
        self._altimeter = common.Altimeter()
        self._request = 0
        self._early_plan = None
        self._route_active = False
        self._obstacle_stop = False
        self._scan = None
        self._scan_time = None
        self._period = 1.0 / p['rate']

        self.create_subscription(
            RouteRequest, 'mission/route_request', self._on_request, common.LATCHED)
        self.create_subscription(PlanReport, 'planner/report', self._on_plan, 10)
        self.create_subscription(MissionStatus, 'mission/status', self._on_mission, 10)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, '/odometry', self._altimeter.update, qos_profile_sensor_data)
        self._command_pub = self.create_publisher(TwistStamped, p['command_topic'], 10)
        self._report_pub = self.create_publisher(FollowerReport, 'follower/report', 10)
        self.create_timer(self._period, self._tick)

    def _on_request(self, msg):
        self._request = msg.request
        self._obstacle_stop = False
        self._tracker.clear()
        if self._early_plan is not None and self._early_plan.request == msg.request:
            self._on_plan(self._early_plan)

    def _on_plan(self, msg):
        if msg.request != self._request:
            self._early_plan = msg
            return
        if msg.state == PlanReport.READY:
            self._tracker.set_path(common.from_path(msg.path))
        elif msg.state == PlanReport.BLOCKED:
            self._tracker.clear()

    def _on_mission(self, msg):
        self._route_active = msg.route_active

    def _on_scan(self, msg):
        self._scan = common.scan_view(msg)
        self._scan_time = common.now_seconds(self)

    def _tick(self):
        if not self._route_active:
            return
        pose = self._pose.latest()
        command = VelocityCommand()
        remaining = 0.0
        if pose is not None and self._scan_is_fresh() and not self._obstacle_stop:
            def clearance_ahead(heading):
                return self._scan.sector_min(
                    heading - pose.yaw, self._p['sector_half_width'])

            command = self._tracker.command(pose.xy, self._period, clearance_ahead)
            remaining = self._tracker.remaining(pose.xy)
            if command.obstacle_stop:
                self._obstacle_stop = True
                self._tracker.clear()
        self._publish(command, remaining)

    def _scan_is_fresh(self):
        if self._scan_time is None:
            return False
        return common.now_seconds(self) - self._scan_time <= self._p['scan_timeout']

    def _publish(self, command, remaining):
        stamp = self.get_clock().now().to_msg()
        twist = TwistStamped()
        twist.header.stamp = stamp
        twist.header.frame_id = 'map'
        twist.twist.linear.x = command.vx
        twist.twist.linear.y = command.vy
        if self._altimeter.altitude is not None:
            twist.twist.linear.z = altitude_command(
                self._altimeter.altitude, self._p['altitude'], self._p['altitude_gain'],
                self._p['max_vertical_speed'])
        self._command_pub.publish(twist)
        report = FollowerReport(
            request=self._request, obstacle_stop=self._obstacle_stop,
            commanded_speed=command.speed, remaining=remaining)
        report.header.stamp = stamp
        self._report_pub.publish(report)


def main():
    common.run_node(FollowerNode)
