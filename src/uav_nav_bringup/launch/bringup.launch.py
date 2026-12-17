import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def include(name, **arguments):
    path = os.path.join(get_package_share_directory('uav_nav_bringup'), 'launch', name)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments=arguments.items())


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false', description='Вікна Gazebo та RViz'),
        DeclareLaunchArgument('scenario', default_value='t2_baseline'),
        DeclareLaunchArgument('variant', default_value='variant_40'),
        DeclareLaunchArgument('output_dir', default_value='results/last'),
        include('simulation.launch.py', gui=LaunchConfiguration('gui')),
        include(
            'navigation.launch.py',
            scenario=LaunchConfiguration('scenario'),
            variant=LaunchConfiguration('variant'),
            output_dir=LaunchConfiguration('output_dir'),
            rviz=LaunchConfiguration('gui')),
    ])
