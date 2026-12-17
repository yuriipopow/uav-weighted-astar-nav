import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition

NODES = (
    'planner', 'path_follower', 'mission_manager', 'safety_monitor', 'scenario', 'visualizer')


def slam_actions(config):
    slam = LifecycleNode(
        package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
        namespace='', output='log',
        parameters=[os.path.join(config, 'slam.yaml'), {'use_sim_time': True}])

    def change(transition):
        return EmitEvent(event=ChangeState(
            lifecycle_node_matcher=matches_action(slam), transition_id=transition))

    configure = RegisterEventHandler(OnProcessStart(
        target_action=slam, on_start=[change(Transition.TRANSITION_CONFIGURE)]))
    activate = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=slam, start_state='configuring', goal_state='inactive',
        entities=[change(Transition.TRANSITION_ACTIVATE)]))
    return [configure, activate, slam]


def navigation_nodes(context, config):
    scenario = LaunchConfiguration('scenario').perform(context)
    parameters = [
        os.path.join(config, 'system.yaml'),
        os.path.join(config, LaunchConfiguration('variant').perform(context) + '.yaml'),
        os.path.join(config, 'scenarios', scenario + '.yaml'),
        {'use_sim_time': True}]
    for path in parameters[:3]:
        if not os.path.isfile(path):
            raise RuntimeError(f'Немає файла конфігурації: {path}')
    nodes = [
        Node(package='uav_nav', executable=name, output='screen', parameters=parameters)
        for name in NODES]
    nodes.append(Node(
        package='uav_nav', executable='mission_logger', output='screen',
        parameters=parameters + [{
            'output_dir': LaunchConfiguration('output_dir'), 'run_name': scenario}]))
    return nodes


def generate_launch_description():
    share = get_package_share_directory('uav_nav_bringup')
    config = os.path.join(share, 'config')
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='t2_baseline'),
        DeclareLaunchArgument('variant', default_value='variant_40'),
        DeclareLaunchArgument('output_dir', default_value='results/last'),
        DeclareLaunchArgument('rviz', default_value='false'),
        *slam_actions(config),
        OpaqueFunction(function=navigation_nodes, args=[config]),
        Node(
            package='rviz2', executable='rviz2', output='log',
            arguments=['-d', os.path.join(share, 'rviz', 'navigation.rviz')],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
