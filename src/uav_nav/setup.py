from setuptools import find_packages, setup

package_name = 'uav_nav'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yurii Popov',
    maintainer_email='student@example.com',
    description='Автономна навігація БпЛА: Weighted A*, виконання маршруту, безпека.',
    license='GPL-3.0-only',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'planner = uav_nav.nodes.planner_node:main',
            'path_follower = uav_nav.nodes.follower_node:main',
            'mission_manager = uav_nav.nodes.mission_node:main',
            'safety_monitor = uav_nav.nodes.safety_node:main',
            'scenario = uav_nav.nodes.obstacle_node:main',
            'visualizer = uav_nav.nodes.visualizer_node:main',
            'mission_logger = uav_nav.nodes.logger_node:main',
        ],
    },
)
