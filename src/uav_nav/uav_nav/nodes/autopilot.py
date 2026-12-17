from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

from uav_nav.nodes.common import now_seconds


class AutopilotClient:

    def __init__(self, node, prefix='/ap'):
        self._node = node
        self._log = node.get_logger()
        self._mode = node.create_client(ModeSwitch, f'{prefix}/mode_switch')
        self._arm = node.create_client(ArmMotors, f'{prefix}/arm_motors')
        self._takeoff = node.create_client(Takeoff, f'{prefix}/experimental/takeoff')
        self._prearm = node.create_client(Trigger, f'{prefix}/prearm_check')
        node.create_subscription(
            Status, f'{prefix}/status', self._on_status,
            QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.armed = False
        self.mode = -1
        self.last_status = None
        self.prearm_ok = False

    def _on_status(self, msg):
        self.armed = msg.armed
        self.mode = msg.mode
        self.last_status = now_seconds(self._node)

    def missing_services(self):
        missing = []
        for client in (self._mode, self._arm, self._takeoff, self._prearm):
            if not client.service_is_ready():
                missing.append(client.srv_name)
        return missing

    def set_mode(self, mode):
        self._call(self._mode, ModeSwitch.Request(mode=mode), 'status', f'режим {mode}')

    def arm(self):
        self._call(self._arm, ArmMotors.Request(arm=True), 'result', 'увімкнення двигунів')

    def takeoff(self, altitude):
        self._call(self._takeoff, Takeoff.Request(alt=altitude), 'status', 'зліт')

    def check_prearm(self):
        future = self._prearm.call_async(Trigger.Request())
        future.add_done_callback(self._on_prearm)

    def _on_prearm(self, future):
        self.prearm_ok = future.exception() is None and future.result().success

    def _call(self, client, request, field, title):
        if not client.service_is_ready():
            self._log.error(f'Сервіс {client.srv_name} недоступний')
            return
        future = client.call_async(request)
        future.add_done_callback(lambda done: self._report(done, field, title))

    def _report(self, future, field, title):
        if future.exception() is not None:
            self._log.error(f'Команда "{title}" не виконана: {future.exception()}')
        elif getattr(future.result(), field):
            self._log.info(f'Команду "{title}" прийнято')
        else:
            self._log.warning(f'Автопілот відхилив команду "{title}"')
