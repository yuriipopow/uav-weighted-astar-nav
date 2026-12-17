from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from ros_gz_interfaces.srv import SpawnEntity
from std_msgs.msg import Bool
from uav_nav_interfaces.msg import PlanReport, RouteRequest

from uav_nav.core.obstacles import placement_allowed, point_ahead
from uav_nav.nodes import common

BOX_SDF = """<sdf version="1.9"><model name="{name}"><static>true</static>
<link name="link"><collision name="c"><geometry><box><size>{size} {size} {height}</size></box>
</geometry></collision><visual name="v"><geometry><box><size>{size} {size} {height}</size></box>
</geometry><material><ambient>0.8 0.2 0.1 1</ambient><diffuse>0.9 0.25 0.1 1</diffuse></material>
</visual></link></model></sdf>"""


class ObstacleNode(Node):

    def __init__(self):
        super().__init__('scenario')
        p = common.declare(
            self, obstacle='none', static_position=[6.2, 2.2], dynamic_waypoint=3,
            dynamic_distance=1.6, dynamic_delay=2.0, drone_margin=1.0, target_margin=0.8,
            size=0.4, height=3.0, world='maze')
        if p['obstacle'] not in ('none', 'static', 'dynamic'):
            raise ValueError(f"Невідомий тип перешкоди: {p['obstacle']}")
        self._p = p
        self._pose = common.PoseSource(self)
        self._client = self.create_client(SpawnEntity, f"/world/{p['world']}/create")
        self._count = 0
        self._targets = {}
        self._points = []
        self._plan_time = None
        self._dynamic_done = p['obstacle'] != 'dynamic'
        self._static_done = p['obstacle'] != 'static'
        self._ready_pub = self.create_publisher(Bool, 'scenario/ready', common.LATCHED)
        self._obstacle_pub = self.create_publisher(
            PointStamped, 'scenario/obstacle', common.LATCHED)
        self.create_subscription(PointStamped, '/clicked_point', self._on_manual, 10)
        self.create_subscription(PlanReport, 'planner/report', self._on_plan, 10)
        self.create_subscription(
            RouteRequest, 'mission/route_request', self._on_request, common.LATCHED)
        self._ready = False
        self.create_timer(0.1, self._tick)

    def _on_manual(self, msg):
        point = (msg.point.x, msg.point.y)
        pose = self._pose.latest()
        if pose is None or not self._allowed(point, pose):
            self.get_logger().warning('Перешкоду відхилено: надто близько до дрона або цілі')
            return
        self._spawn(point)

    def _on_request(self, msg):
        self._points = []
        if msg.active:
            self._targets[msg.waypoint] = (msg.target.x, msg.target.y)

    def _on_plan(self, msg):
        if msg.state == PlanReport.READY and msg.waypoint + 1 == self._p['dynamic_waypoint']:
            self._points = common.from_path(msg.path)
            self._plan_time = common.now_seconds(self)

    def _allowed(self, point, pose):
        return placement_allowed(
            point, pose.xy, self._targets.values(),
            self._p['drone_margin'], self._p['target_margin'])

    def _tick(self):
        if not self._ready and self._client.service_is_ready():
            if not self._static_done:
                self._static_done = True
                self._spawn(tuple(self._p['static_position']))
            self._ready = True
            self._ready_pub.publish(Bool(data=True))
        if not self._dynamic_done and self._points:
            self._try_dynamic()

    def _try_dynamic(self):
        if common.now_seconds(self) - self._plan_time < self._p['dynamic_delay']:
            return
        pose = self._pose.latest()
        if pose is None:
            return
        point = point_ahead(self._points, pose.xy, self._p['dynamic_distance'])
        if point is not None and self._allowed(point, pose):
            self._dynamic_done = True
            self._spawn(point)

    def _spawn(self, point):
        self._count += 1
        request = SpawnEntity.Request()
        factory = request.entity_factory
        factory.name = f'obstacle_{self._count}'
        factory.sdf = BOX_SDF.format(
            name=factory.name, size=self._p['size'], height=self._p['height'])
        factory.pose.position = common.to_point(point, self._p['height'] / 2.0)
        factory.pose.orientation.w = 1.0
        self._client.call_async(request).add_done_callback(
            lambda future: self._spawned(future, point))

    def _spawned(self, future, point):
        if future.exception() is not None or not future.result().success:
            self.get_logger().error('Gazebo не створив перешкоду')
            return
        self.get_logger().info(f'Створено перешкоду в точці ({point[0]:.2f}; {point[1]:.2f})')
        msg = PointStamped(point=common.to_point(point))
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        self._obstacle_pub.publish(msg)


def main():
    common.run_node(ObstacleNode)
