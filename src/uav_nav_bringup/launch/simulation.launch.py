import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HOME = '-35.3632621,149.1652374,10.0,90'


def generate_launch_description():
    share = get_package_share_directory('uav_nav_bringup')
    models = os.pathsep.join([
        os.path.join(share, 'models'), '/opt/stage/models',
        os.environ.get('GZ_SIM_RESOURCE_PATH', '')])
    gui = LaunchConfiguration('gui')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false', description='Вікно Gazebo'),
        DeclareLaunchArgument('x', default_value='8.1'),
        DeclareLaunchArgument('y', default_value='3.0'),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', models),
        ExecuteProcess(
            cmd=['gz', 'sim', '-s', '-r', '-v2', '--headless-rendering',
                 os.path.join(share, 'worlds', 'maze.sdf')],
            name='gazebo_server', output='log'),
        ExecuteProcess(
            cmd=['gz', 'sim', '-g', '-v1', '--gui-config',
                 os.path.join(share, 'config', 'gui.config')],
            name='gazebo_gui', output='log', condition=IfCondition(gui)),
        Node(
            package='ros_gz_sim', executable='create', output='log',
            arguments=['-world', 'maze', '-name', 'iris',
                       '-file', os.path.join(share, 'models', 'iris_with_lidar', 'model.sdf'),
                       '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                       '-z', '0.2']),
        Node(
            package='ros_gz_bridge', executable='parameter_bridge', output='log',
            parameters=[{'config_file': os.path.join(share, 'config', 'bridge.yaml')}]),
        Node(
            package='tf2_ros', executable='static_transform_publisher', output='log',
            arguments=['--z', '0.075077', '--frame-id', 'base_link',
                       '--child-frame-id', 'base_scan']),
        Node(
            package='micro_ros_agent', executable='micro_ros_agent', output='log',
            arguments=['udp4', '-p', '2019']),
        TimerAction(period=3.0, actions=[ExecuteProcess(
            cmd=['arducopter', '--model', 'JSON', '--speedup', '1', '--slave', '0',
                 '--sim-address', '127.0.0.1', '-I0', '--wipe', '--serial0', 'tcp:0', '--home', HOME,
                 '--defaults', os.path.join(share, 'config', 'iris.parm')],
            cwd=tempfile.mkdtemp(prefix='sitl_'), name='ardupilot_sitl', output='log')]),
    ])
