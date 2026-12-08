from setuptools import setup


package_name = 'waypoint_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/waypoint_navigation']),
        (f'share/{package_name}', ['package.xml']),
        (f'share/{package_name}/launch', ['launch/live_slam_navigation.launch.py']),
        (f'share/{package_name}/behavior_trees', [
            'behavior_trees/navigate_waypoint.xml', 'behavior_trees/navigate_reverse.xml',
            'behavior_trees/no_recovery.xml',
        ]),
        (f'share/{package_name}/rviz', ['rviz/waypoints.rviz']),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'waypoint_return = waypoint_navigation.waypoint_return:main',
            'box_docker = waypoint_navigation.box_docker:main',
        ],
    },
)
