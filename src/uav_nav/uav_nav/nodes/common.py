import math

from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from uav_nav.core.scan import ScanView, yaw_from_quaternion

LATCHED = QoSProfile(
    depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class Pose:

    def __init__(self, x, y, yaw, stamp):
        self.x = x
        self.y = y
        self.yaw = yaw
        self.stamp = stamp
        self.xy = (x, y)


class PoseSource:

    def __init__(self, node):
        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, node)

    def latest(self, frame='base_link'):
        try:
            tf = self._buffer.lookup_transform('map', frame, Time())
        except TransformException:
            return None
        t = tf.transform.translation
        q = tf.transform.rotation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        stamp = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
        return Pose(t.x, t.y, yaw, stamp)


class Altimeter:

    def __init__(self):
        self._ground = None
        self.altitude = None

    def update(self, odometry):
        z = odometry.pose.pose.position.z
        if self._ground is None:
            self._ground = z
        self.altitude = z - self._ground


def now_seconds(node):
    return node.get_clock().now().nanoseconds * 1e-9


def declare(node, **defaults):
    values = {}
    for name, value in defaults.items():
        values[name] = node.declare_parameter(name, value).value
    return values


def scan_view(msg):
    return ScanView(
        msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max)


def to_point(xy, z=0.0):
    return Point(x=float(xy[0]), y=float(xy[1]), z=float(z))


def to_path(points, stamp, frame, z=0.0):
    path = Path()
    path.header.stamp = stamp
    path.header.frame_id = frame
    for x, y in points:
        pose = PoseStamped()
        pose.header = path.header
        pose.pose.position = to_point((x, y), z)
        pose.pose.orientation.w = 1.0
        path.poses.append(pose)
    return path


def from_path(path):
    return [(p.pose.position.x, p.pose.position.y) for p in path.poses]


def horizontal_speed(odometry):
    v = odometry.twist.twist.linear
    return math.hypot(v.x, v.y)


def run_node(factory):
    rclpy.init()
    node = factory()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, SystemExit):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
