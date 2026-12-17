from ardupilot_msgs.msg import Status
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from uav_nav_interfaces.msg import SafetyReport

from uav_nav.core.safety import SafetyEvaluator, SafetySettings
from uav_nav.nodes import common


class SafetyNode(Node):

    def __init__(self):
        super().__init__('safety_monitor')
        p = common.declare(
            self, critical_distance=0.25, critical_count=3, odometry_timeout=1.0,
            scan_timeout=1.0, map_timeout=5.0, tf_timeout=1.0, autopilot_timeout=3.0,
            rate=10.0, autopilot_prefix='/ap')
        timeouts = {
            'odometry': p['odometry_timeout'], 'scan': p['scan_timeout'],
            'map': p['map_timeout'], 'tf': p['tf_timeout'],
            'autopilot': p['autopilot_timeout']}
        self._evaluator = SafetyEvaluator(SafetySettings(
            critical_distance=p['critical_distance'], critical_count=p['critical_count'],
            data_timeouts=timeouts))
        self._pose = common.PoseSource(self)
        self._last_reason = None
        self.create_subscription(
            Odometry, '/odometry', lambda m: self._seen('odometry'), qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(
            OccupancyGrid, '/map', lambda m: self._seen('map'), common.LATCHED)
        self.create_subscription(
            Status, f"{p['autopilot_prefix']}/status", lambda m: self._seen('autopilot'),
            QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
        self._pub = self.create_publisher(SafetyReport, 'safety/report', 10)
        self.create_timer(1.0 / p['rate'], self._tick)

    def _seen(self, source):
        self._evaluator.data_received(source, common.now_seconds(self))

    def _on_scan(self, msg):
        self._seen('scan')
        self._evaluator.range_received(common.scan_view(msg).min_range)

    def _tick(self):
        pose = self._pose.latest()
        if pose is not None:
            self._evaluator.data_received('tf', pose.stamp)
        safe, reason = self._evaluator.evaluate(common.now_seconds(self))
        if reason != self._last_reason:
            self._last_reason = reason
            self.get_logger().info(reason or 'Усі дані актуальні')
        msg = SafetyReport(safe=safe, reason=reason, min_range=self._evaluator.min_range)
        msg.header.stamp = self.get_clock().now().to_msg()
        self._pub.publish(msg)


def main():
    common.run_node(SafetyNode)
