from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    ResetLaunchConfigurations,
    Shutdown,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml


VELOCITY_TOPIC = '/waypoint_navigation/cmd_vel'
DRIVE_REQUEST_TOPIC = '/waypoint_navigation/drive_request'


def include_launch(package, filename, **arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare(package), 'launch', filename])
        ),
        launch_arguments=arguments.items(),
    )


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    odom_topic = LaunchConfiguration('odom_topic')
    start_motor = LaunchConfiguration('start_motor')
    mapping = GroupAction(
        condition=IfCondition(LaunchConfiguration('start_mapping')),
        actions=[
            SetParameter(name='use_sim_time', value=use_sim_time),
            GroupAction(actions=[
                include_launch('velodyne_driver', 'velodyne_driver_node-VLP16-launch.py'),
            ]),
            GroupAction(actions=[
                include_launch('velodyne_pointcloud', 'velodyne_transform_node-VLP16-launch.py'),
            ]),
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='velodyne_mount',
                arguments=[
                    '--x', '0', '--y', '0', '--z', '0.8', '--yaw', '3.14159',
                    '--frame-id', 'base_link', '--child-frame-id', 'velodyne',
                ],
            ),
            GroupAction(actions=[
                # RealSense validates every launch configuration in its scope.
                ResetLaunchConfigurations(),
                include_launch(
                    'realsense2_camera', 'rs_launch.py',
                    **{
                        'rgb_camera.color_profile': '320x240x30',
                        'align_depth.enable': 'true',
                        'enable_sync': 'true',
                        'enable_gyro': 'true',
                        'enable_accel': 'true',
                        'unite_imu_method': '2',
                    },
                ),
            ]),
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='camera_mount',
                arguments=[
                    '--x', '0.15', '--y', '0', '--z', '0.30',
                    '--frame-id', 'base_link', '--child-frame-id', 'camera_link',
                ],
            ),
            Node(
                package='imu_filter_madgwick',
                executable='imu_filter_madgwick_node',
                parameters=[{'use_mag': False, 'world_frame': 'enu', 'publish_tf': False}],
                remappings=[('imu/data_raw', '/camera/camera/imu'), ('imu/data', '/imu/data')],
            ),
            Node(
                package='pointcloud_to_laserscan',
                executable='pointcloud_to_laserscan_node',
                parameters=[{
                    'min_height': -2.0, 'max_height': 2.0,
                    'range_min': 0.2, 'range_max': 20.0,
                }],
                remappings=[('cloud_in', '/velodyne_points'), ('scan', '/scan')],
            ),
            GroupAction(actions=[
                SetParameter(name='deskewing', value=True),
                include_launch(
                    'rtabmap_launch', 'rtabmap.launch.py',
                    use_sim_time=use_sim_time,
                    database_path=LaunchConfiguration('database_path'),
                    frame_id='base_link',
                    map_frame_id='map',
                    map_topic='/map',
                    vo_frame_id='odom',
                    odom_topic=odom_topic,
                    visual_odometry='false',
                    icp_odometry='true',
                    subscribe_rgbd='true',
                    wait_for_transform='0.5',
                    approx_sync_max_interval='0.5',
                    rgbd_sync='true',
                    rgb_topic='/camera/camera/color/image_raw',
                    depth_topic='/camera/camera/aligned_depth_to_color/image_raw',
                    camera_info_topic='/camera/camera/color/camera_info',
                    subscribe_scan_cloud='true',
                    scan_cloud_topic='/velodyne_points',
                    scan_topic='/unused_icp_scan',
                    imu_topic='/imu/data',
                    wait_imu_to_init='true',
                    approx_sync='true',
                    qos='2',
                    # RTAB-Map also uses qos_image for ICP's odometry publisher.
                    qos_image='1',
                    odom_sensor_sync='false',
                    topic_queue_size='50',
                    sync_queue_size='50',
                    rtabmap_viz='false',
                    rviz='false',
                    odom_args=(
                        '--Reg/Strategy 1 --Icp/VoxelSize 0.1 '
                        '--Icp/MaxCorrespondenceDistance 0.5 --Icp/Iterations 15 '
                        '--Icp/PointToPlane true --Icp/PointToPlaneK 20 '
                        '--Icp/CorrespondenceRatio 0.1 --OdomF2M/ScanMaxSize 15000 '
                        '--OdomF2M/ScanSubtractRadius 0.1 --Odom/ScanKeyFrameThr 0.6'
                    ),
                    args=(
                        '--Reg/Strategy 2 --Reg/Force3DoF true --Grid/Sensor 2 '
                        '--Grid/3D false --Grid/RayTracing true --Grid/CellSize 0.05 '
                        '--Grid/RangeMax 10.0 --Grid/MaxObstacleHeight 1.5 '
                        '--Grid/DepthDecimation 4 --RGBD/NeighborLinkRefining true'
                    ),
                ),
            ]),
        ],
    )

    nav_params = RewrittenYaml(
        source_file=LaunchConfiguration('params_file'),
        param_rewrites={
            'odom_topic': odom_topic,
            'planner_server.ros__parameters.GridBased.allow_unknown': 'false',
            'global_costmap.global_costmap.ros__parameters.static_layer.map_topic': '/map',
            'collision_monitor.ros__parameters.cmd_vel_in_topic': DRIVE_REQUEST_TOPIC,
            'collision_monitor.ros__parameters.cmd_vel_out_topic': VELOCITY_TOPIC,
            'enable_stamped_cmd_vel': 'false',
        },
        convert_types=True,
    )

    return LaunchDescription([
        DeclareLaunchArgument('params_file', description='Path to the repository nav2_params.yaml'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('odom_topic', default_value='/icp_odom'),
        DeclareLaunchArgument(
            'velodyne_yaw', default_value='0.0',
            description='Yaw of the Velodyne mount relative to base_link, in radians.',
        ),
        DeclareLaunchArgument(
            'database_path', default_value='',
            description='RTAB-Map database path. Empty starts a fresh, in-memory map.',
        ),
        DeclareLaunchArgument(
            'start_mapping', default_value='true',
            description='Start the physical sensors, ICP odometry and RTAB-Map.',
        ),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument(
            'start_motor', default_value='false',
            description='Start the Arduino interface on the collision monitor output.',
        ),
        DeclareLaunchArgument(
            'motor_log_level', default_value='info',
            description='Set to debug to log wheel commands written to the Arduino serial port.',
        ),
        LogInfo(msg=['Arduino interface requested (start_motor): ', start_motor]),
        mapping,
        GroupAction(actions=[
            include_launch(
                'nav2_bringup', 'navigation_launch.py',
                params_file=nav_params, use_sim_time=use_sim_time, use_composition='False',
            ),
        ]),
        Node(
            package='motor_interface', executable='drive_command_filter', output='screen',
            # Read the same trims as the serial bridge and the same bounds as the smoother.
            parameters=[
                RewrittenYaml(
                    source_file=LaunchConfiguration('params_file'), param_rewrites={},
                    key_rewrites={source: 'drive_command_filter'},
                )
                for source in ('motor_interface', 'velocity_smoother')
            ] + [{'use_sim_time': use_sim_time}],
            remappings=[('drive_request', DRIVE_REQUEST_TOPIC)],
            on_exit=Shutdown(reason='The drive command filter exited.'),
        ),
        Node(
            package='waypoint_navigation', executable='waypoint_return', output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'waypoint_behavior_tree': PathJoinSubstitution([
                    FindPackageShare('waypoint_navigation'), 'behavior_trees', 'navigate_to_waypoint.xml',
                ]),
            }],
            on_exit=Shutdown(reason='The waypoint return node exited.'),
        ),
        Node(
            package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
            arguments=[
                '-d', PathJoinSubstitution([
                    FindPackageShare('waypoint_navigation'), 'rviz', 'waypoints.rviz',
                ]),
            ],
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='motor_interface', executable='arduino_interface',
            condition=IfCondition(start_motor),
            parameters=[LaunchConfiguration('params_file')],
            remappings=[('cmd_vel', VELOCITY_TOPIC)],
            ros_arguments=['--log-level', LaunchConfiguration('motor_log_level')],
            output='screen',
        ),
    ])
