import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

TOPICS = {
    '/clock': 'Gazebo, модельний час', '/odometry': 'Gazebo, одометрія',
    '/scan': 'Gazebo, LiDAR', '/map': 'slam_toolbox, карта',
    '/ap/status': 'ArduPilot, стан', '/planner/report': 'планувальник',
    '/follower/report': 'виконання шляху', '/mission/status': 'місія',
    '/safety/report': 'контроль безпеки'}
SERVICES = {
    '/ap/mode_switch': 'режим польоту', '/ap/arm_motors': 'двигуни',
    '/ap/experimental/takeoff': 'зліт', '/ap/prearm_check': 'передпольотний контроль',
    '/world/maze/create': 'створення перешкод'}
TRANSFORMS = [('map', 'odom'), ('odom', 'base_link'), ('base_link', 'base_scan')]


def has_transform(buffer, target, source):
    try:
        buffer.lookup_transform(target, source, Time())
        return True
    except TransformException:
        return False


def main():
    rclpy.init()
    node = Node('system_check')
    buffer = Buffer()
    TransformListener(buffer, node)
    deadline = time.monotonic() + 8.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    results = [(f'тема {name}', title, node.count_publishers(name) > 0)
               for name, title in TOPICS.items()]
    services = {name for name, _ in node.get_service_names_and_types()}
    results += [(f'сервіс {name}', title, name in services) for name, title in SERVICES.items()]
    results += [(f'TF {a} -> {b}', 'трансформація', has_transform(buffer, a, b))
                for a, b in TRANSFORMS]
    for name, title, ok in results:
        print(f"[{'OK' if ok else 'НЕМАЄ'}] {name} ({title})")
    failed = sum(not ok for _, _, ok in results)
    print(f'Перевірено: {len(results)}, помилок: {failed}')
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(bool(failed))


if __name__ == '__main__':
    main()
