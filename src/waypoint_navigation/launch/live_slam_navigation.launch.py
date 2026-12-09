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
from launch.substitutions import (
    EqualsSubstitution, IfElseSubstitution, LaunchConfiguration, PathJoinSubstitution,
)
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import ReplaceString, RewrittenYaml


VELOCITY_TOPIC = '/waypoint_navigation/cmd_vel'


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
    timing_trial = LaunchConfiguration('timing_trial')
    reverse_return = LaunchConfiguration('reverse_return')
    dock_at_turnaround = LaunchConfiguration('dock_at_turnaround')
    lidar_only = LaunchConfiguration('lidar_only_mapping')
    with_camera = IfElseSubstitution(lidar_only, if_value='false', else_value='true')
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
                    '--x', '0', '--y', '0', '--z', '0.8',
                    '--yaw', LaunchConfiguration('velodyne_yaw'),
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
                    # lidar_only_mapping drops the camera from RTAB-Map, to compare pose delay with RGB-D sync.
                    depth=with_camera,
                    subscribe_rgb=with_camera,
                    subscribe_rgbd=with_camera,
                    wait_for_transform='0.5',
                    approx_sync_max_interval='0.5',
                    rgbd_sync=with_camera,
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
                    odom_args=[
                        '--Reg/Strategy 1 --Icp/VoxelSize ',
                        LaunchConfiguration('icp_voxel_size'),
                        # A turn of 0.1 rad moves a wall 5 m away by 0.5 m between scans.
                        ' --Icp/MaxCorrespondenceDistance 0.8 --Icp/Iterations 10 '
                        '--Icp/Epsilon 0.001 --Icp/OutlierRatio 0.7 '
                        # Search from the last good pose, turned by the IMU. The default extrapolates the last
                        # velocity for as long as tracking is lost, so the search runs away from the robot.
                        '--Odom/GuessMotion false --Icp/MaxTranslation 1.0 '
                        '--Icp/PointToPlane true --Icp/PointToPlaneK 20 '
                        '--Icp/CorrespondenceRatio 0.1 --OdomF2M/ScanMaxSize 10000 '
                        '--OdomF2M/ScanSubtractRadius ',
                        LaunchConfiguration('icp_voxel_size'),
                        # Each keyframe costs about 0.1 s. At 0.6 every scan became one while driving.
                        ' --Odom/ScanKeyFrameThr 0.4',
                        IfElseSubstitution(
                            EqualsSubstitution(timing_trial, 'icp'),
                            if_value=' --Icp/DownsamplingStep 2',
                        ),
                    ],
                    args=[
                        '--Reg/Strategy 2 --Reg/Force3DoF true --Grid/Sensor ',
                        IfElseSubstitution(lidar_only, if_value='0', else_value='2'),
                        ' --Grid/3D false --Grid/RayTracing true --Grid/CellSize 0.05 '
                        '--Grid/RangeMax 10.0 --Grid/MaxObstacleHeight 1.5 '
                        '--Grid/DepthDecimation 4 --RGBD/NeighborLinkRefining true'
                        # On full runs each map update took about 1.0 s of its 1 s budget while driving, and
                        # ICP odometry paused for up to 2.4 s. RTAB-Map turns on ICP proximity detection for
                        # LiDAR maps (one more ICP per new node); turn it off, and refine links on the same
                        # 0.20 m voxels as odometry instead of the 0.05 m default.
                        ' --RGBD/ProximityPathMaxNeighbors 0 --Icp/VoxelSize ',
                        LaunchConfiguration('icp_voxel_size'),
                    ],
                ),
            ]),
        ],
    )

    # Only the live ICP stack needs pose-timed alignment. Respect other controller choices.
    params_file = ReplaceString(
        source_file=LaunchConfiguration('params_file'),
        replacements={
            'nav2_rotation_shim_controller::RotationShimController':
                'fridgebot_controller::PoseTimedRotationShim',
        },
    )
    nav_params = RewrittenYaml(
        source_file=params_file,
        param_rewrites={
            'odom_topic': odom_topic,
            'planner_server.ros__parameters.GridBased.allow_unknown': 'false',
            'global_costmap.global_costmap.ros__parameters.static_layer.map_topic': '/map',
            'collision_monitor.ros__parameters.cmd_vel_out_topic': VELOCITY_TOPIC,
            'enable_stamped_cmd_vel': 'false',
            # The installed tree, wherever the workspace is.
            'bt_navigator.ros__parameters.default_nav_to_pose_bt_xml': PathJoinSubstitution([
                FindPackageShare('waypoint_navigation'), 'behavior_trees', 'no_recovery.xml',
            ]),
        },
        convert_types=True,
    )

    return LaunchDescription([
        DeclareLaunchArgument('params_file', description='Path to the repository nav2_params.yaml'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('odom_topic', default_value='/icp_odom'),
        DeclareLaunchArgument(
            'velodyne_yaw', default_value='3.14159',
            description='Yaw of the Velodyne mount relative to base_link, in radians.',
        ),
        DeclareLaunchArgument(
            'timing_trial', default_value='baseline', choices=['baseline', 'icp'],
            description='Use the supplied settings or downsample ICP by 2.',
        ),
        DeclareLaunchArgument(
            'icp_voxel_size', default_value='0.20',
            description='Voxel size in meters for ICP odometry. Use 0.15 to compare the prior setting.',
        ),
        DeclareLaunchArgument(
            'database_path', default_value='',
            description='RTAB-Map database path. Empty starts a fresh, in-memory map.',
        ),
        DeclareLaunchArgument(
            'start_mapping', default_value='true',
            description='Start the physical sensors, ICP odometry and RTAB-Map.',
        ),
        DeclareLaunchArgument(
            'lidar_only_mapping', default_value='false', choices=['true', 'false'],
            description='Map with the Velodyne alone, without RealSense RGB-D sync. For comparing pose delay.',
        ),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument(
            'nav2_log_level', default_value=LaunchConfiguration('log_level', default='info'),
            description='Nav2 logging level or logger rule, e.g. controller_server:=debug.',
        ),
        DeclareLaunchArgument(
            'start_motor', default_value='false',
            description='Start the Arduino interface on the collision monitor output.',
        ),
        DeclareLaunchArgument(
            'reverse_return', default_value='true',
            description='Back up to points behind the robot and retrace the route without turning around.',
        ),
        DeclareLaunchArgument(
            'motor_log_level', default_value='info',
            description='Set to debug to log wheel commands written to the Arduino serial port.',
        ),
        DeclareLaunchArgument(
            'dock_at_turnaround', default_value='false',
            description='Dock to the brown box at the turnaround point, then back out and return. '
                        'Needs the image_converter perception node.',
        ),
        LogInfo(msg=[
            'Arduino interface requested (start_motor): ', start_motor,
            ', timing trial: ', timing_trial,
            ', reverse return: ', reverse_return,
            ', dock at turnaround: ', dock_at_turnaround,
        ]),
        mapping,
        GroupAction(actions=[
            include_launch(
                'nav2_bringup', 'navigation_launch.py',
                params_file=nav_params, use_sim_time=use_sim_time, use_composition='False',
                log_level=LaunchConfiguration('nav2_log_level'),
            ),
        ]),
        Node(
            package='waypoint_navigation', executable='waypoint_return', output='screen',
            # The waypoint_return section of the params file, then the launch settings below.
            parameters=[LaunchConfiguration('params_file'), {
                'use_sim_time': use_sim_time,
                'enable_icp_recovery': LaunchConfiguration('start_mapping'),
                'waypoint_position_tree': PathJoinSubstitution([
                    FindPackageShare('waypoint_navigation'), 'behavior_trees', 'navigate_waypoint.xml',
                ]),
                'reverse_return_tree': ParameterValue(
                    IfElseSubstitution(
                        reverse_return,
                        if_value=PathJoinSubstitution([
                            FindPackageShare('waypoint_navigation'), 'behavior_trees', 'navigate_reverse.xml',
                        ]),
                    ),
                    value_type=str,
                ),
                'dock_at_turnaround': ParameterValue(dock_at_turnaround, value_type=bool),
            }],
            on_exit=Shutdown(reason='The waypoint return node exited.'),
        ),
        Node(
            # Idle until it receives a dock or undock goal. Reads the box_docker section of the params file.
            package='waypoint_navigation', executable='box_docker', output='screen',
            parameters=[LaunchConfiguration('params_file'), {'use_sim_time': use_sim_time}],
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
