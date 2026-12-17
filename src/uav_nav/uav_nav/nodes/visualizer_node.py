from rclpy.node import Node
from uav_nav_interfaces.msg import MissionStatus, RouteRequest, WaypointReport
from visualization_msgs.msg import Marker, MarkerArray

from uav_nav.nodes import common

ACTIVE = (0.95, 0.55, 0.05)
REACHED = (0.1, 0.6, 0.25)


class VisualizerNode(Node):

    def __init__(self):
        super().__init__('visualizer')
        self._p = common.declare(self, tolerance=0.2, status_position=[4.5, 7.9])
        self._targets = {}
        self._reached = set()
        self._status = ''
        self.create_subscription(
            RouteRequest, 'mission/route_request', self._on_request, common.LATCHED)
        self.create_subscription(WaypointReport, 'mission/waypoint', self._on_waypoint, 10)
        self.create_subscription(MissionStatus, 'mission/status', self._on_status, 10)
        self._pub = self.create_publisher(MarkerArray, 'mission/markers', common.LATCHED)
        self.create_timer(0.5, self._publish)

    def _on_request(self, msg):
        if msg.active:
            self._targets[msg.waypoint] = (msg.target.x, msg.target.y)

    def _on_waypoint(self, msg):
        self._reached.add(msg.waypoint)

    def _on_status(self, msg):
        self._status = f'{msg.state}  {len(self._reached)}/{msg.waypoint_count}'

    def _marker(self, namespace, index, kind, position, scale, colour, text=''):
        marker = Marker(ns=namespace, id=index, type=kind, action=Marker.ADD, text=text)
        marker.header.frame_id = 'map'
        marker.pose.position = common.to_point(position, 0.3)
        marker.pose.orientation.w = 1.0
        marker.scale.x, marker.scale.y, marker.scale.z = scale
        marker.color.r, marker.color.g, marker.color.b = colour
        marker.color.a = 1.0
        return marker

    def _publish(self):
        size = 2 * self._p['tolerance']
        markers = [self._marker(
            'status', 0, Marker.TEXT_VIEW_FACING, self._p['status_position'],
            (0.0, 0.0, 0.5), (1.0, 1.0, 1.0), self._status)]
        for index, (x, y) in self._targets.items():
            colour = REACHED if index in self._reached else ACTIVE
            markers.append(self._marker(
                'waypoints', index, Marker.CYLINDER, (x, y), (size, size, 0.05), colour))
            markers.append(self._marker(
                'numbers', index, Marker.TEXT_VIEW_FACING, (x + 0.3, y + 0.3),
                (0.0, 0.0, 0.4), (0.0, 0.0, 0.0), f'P{index + 1}'))
        self._pub.publish(MarkerArray(markers=markers))


def main():
    common.run_node(VisualizerNode)
