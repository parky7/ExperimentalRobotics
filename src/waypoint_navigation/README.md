# Live RTAB-Map waypoint navigation

The Jazzy launch starts the Velodyne, RealSense, IMU filter, and RTAB-Map pipeline from `commands`, plus Nav2 and the waypoint coordinator. RTAB-Map publishes `/map` and `map → odom`. Its ICP node publishes `/icp_odom` and `odom → base_link`. Nav2 uses the live occupancy grid and `/scan` from the Velodyne point cloud converter.

## Build and launch

Run from the repository root on the ROS 2 Jazzy machine. Source any overlay where your sensor and navigation packages are installed before building.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to waypoint_navigation
source install/setup.bash
ros2 launch waypoint_navigation live_slam_navigation.launch.py \
  params_file:="$PWD/nav2_config/nav2_params.yaml"
```

Stop any previous mapping or navigation session before starting this launch. Motor control is off by default. With the motor drive disconnected, check that RViz shows the live map and robot pose, and that Nav2 has active lifecycle nodes. The collision monitor publishes its output on `/waypoint_navigation/cmd_vel`. The launch option `start_motor:=true` connects the included Arduino interface to that topic for a hardware run after the scan, odometry, TF, and stop behavior have been verified.

- `rviz:=false` runs headless. On the base station, use the robot’s ROS domain and run the command below from the repository root.
- `start_mapping:=false` uses an existing stack that publishes `/map`, `/scan`, reliable odometry, and the `map → odom → base_link` transforms. Set `odom_topic:=/odom` if that stack uses `/odom`, and `use_sim_time:=true` with a simulator publishing `/clock`.
- `database_path:=/path/to/session.db` saves the RTAB-Map database to a new file or resumes an existing one. The default starts a fresh map in memory.
- `velodyne_yaw:=3.141592653589793` applies a 180° rotation about the vertical axis for an upright, backwards-facing mount. The default is `0.0` radians.

```bash
source /opt/ros/jazzy/setup.bash
test -r src/waypoint_navigation/rviz/waypoints.rviz && \
  rviz2 -d "$PWD/src/waypoint_navigation/rviz/waypoints.rviz"
```

To check the mount with drive power off, start a fresh mapping session and temporarily set the RViz Fixed Frame to `base_link`. Add a **LaserScan** display on `/scan` with **Best Effort** reliability. An object placed in front of the chassis should appear on the red `+X` side of the `base_link` axes. Try the 180° yaw if the object appears on `−X` with the default yaw. Restore the Fixed Frame to `map` before publishing waypoints.

## Check a missing map

With the motors off and the launch running, use a second terminal on the robot with the same ROS environment. Check for an actual grid and transform.

```bash
timeout 15s ros2 topic echo /map --once --qos-durability transient_local --field info
timeout 10s ros2 run tf2_ros tf2_echo map base_link
```

- If the robot receives neither, check the RTAB-Map and ICP logs. Run `ros2 topic list -t` on the robot and look for `/icp_odom`, `/velodyne_points`, `/imu/data`, and `/rtabmap/rgbd_image`.
- If both checks work on the robot, repeat them on the base station. A remote-only failure points to ROS discovery or network settings. Compare `ROS_DOMAIN_ID` and check that discovery covers both computers.
- If both checks work on the base station, verify RViz shows **Live Map** and **Robot Pose** in the Displays panel. A view with only **Grid** can mean RViz fell back to its default because the supplied file path was missing.

## Check TF warnings with a visible map

If RViz shows `map` and `odom` as OK while `base_link`, `velodyne`, and the camera frames warn, check the ICP odometry transform first. The sensor frames hang off `base_link`, so one missing or stale transform can affect the entire branch. Keep drive power off and run these from a second terminal on the robot.

```bash
timeout 10s ros2 run tf2_ros tf2_echo odom base_link
timeout 10s ros2 run tf2_ros tf2_echo map base_link
```

- If `odom → base_link` is missing or its timestamps stop advancing, look for warnings from `/rtabmap/icp_odometry`. Check whether `/velodyne_points`, `/imu/data`, and `/icp_odom` are arriving with `ros2 topic hz <topic>`. ICP can still publish odometry messages when tracking is lost, so verify the TF timestamps too.
- If `odom → base_link` updates but `map → base_link` fails, check for timestamp or extrapolation errors in `tf2_echo` and the RTAB-Map logs. Both dynamic transforms need overlapping timestamps.
- If both transforms update on the robot, repeat the checks on the base station. Compare the ROS domain and discovery settings if the transforms fail only there. Check clock synchronization if the output reports timestamp errors.

## Select the route in RViz

The supplied top-down view has two **Publish Point** buttons. The **Tool Properties** panel shows their topic names.

1. Wait for the live map and robot axes to appear. Click the **left Publish Point** button (`/clicked_point`), then click a free spot on the map. Repeat for each outbound waypoint. The node records home at the first dispatched goal and queues any additional clicks in order.
2. Click the **right Publish Point** button (`/turnaround_point`), then click the final outbound point. When Nav2 reports success there, the node returns through the successfully reached outbound waypoints in reverse order and finishes at the original home pose.
3. To cancel the route, call the coordinator’s service. A goal failure or cancellation clears the mission. The next valid click starts a new route from the robot’s current location.

```bash
ros2 service call /waypoint_return/cancel std_srvs/srv/Trigger '{}'
```

Goals must be in known free map cells. Nav2 plans each leg independently, so put waypoints at the corners or doorways you want to revisit. RTAB-Map loop closures can shift features relative to previously clicked map coordinates. If a stored waypoint is no longer free, the coordinator stops sending goals and clears the route.

## Check the mapping speed limits

In `nav2_config/nav2_params.yaml`, set `controller_server.ros__parameters.FollowPath.vx_max` and `vx_min` for forward and reverse command limits in m/s. Set `FollowPath.wz_max` for the turn command limit in rad/s and `FollowPath.az_max` for angular acceleration in rad/s². Match the first and third entries in `velocity_smoother.ros__parameters.max_velocity` and `min_velocity` to the linear and angular limits. The third entry in `max_accel` controls the smoother's angular acceleration. `behavior_server.ros__parameters.max_rotational_vel` sets the separate recovery-spin limit.

For sharp heading changes, the Nav2 Rotation Shim requests an in-place turn at up to `FollowPath.rotate_to_heading_angular_vel` (`0.65` rad/s) before handing the path to MPPI. With `FollowPath.rotate_to_heading_once` disabled, it checks alignment again when the path is replanned. The smoother's `deadband_velocity` zeros commands below the specified threshold. The Arduino interface scales down both wheel commands on curves when one would exceed the serial command limit, which preserves the steering ratio.

The local and global `inflation_layer.inflation_radius` values set the obstacle cost margin to `0.50` m. The configured robot footprint radius is `0.22` m. The progress checker counts either `0.5` m of translation or about `14°` of rotation toward its 10-second progress deadline.

After syncing the changes to the robot, rebuild with `colcon build --symlink-install --packages-up-to waypoint_navigation`. Verify `ros2 pkg prefix nav2_rotation_shim_controller` finds the Jazzy plugin before relaunching.

Check the active settings from a second robot terminal with drive power off.

```bash
ros2 param get /controller_server FollowPath.vx_max
ros2 param get /controller_server FollowPath.wz_max
ros2 param get /controller_server FollowPath.rotate_to_heading_angular_vel
ros2 param get /velocity_smoother max_velocity
ros2 topic echo /waypoint_navigation/cmd_vel
```

With the repository settings, the smoother should report `[2.0, 0.0, 0.65]`. Verify the final commands while sending and canceling a waypoint. The robot's actual ground speed and minimum usable wheel command depend on the motors and Arduino firmware.

## Check a waypoint that produces no motion

Keep physical motor drive power off while checking ROS commands. You can keep the Arduino connected by USB. To check the Arduino connection from ROS, add `start_motor:=true` to the robot launch and look for `Motor Interface Started` or a `/dev/ttyACM0` error.

Add `motor_log_level:=debug` to see the signed wheel commands that the interface writes to the serial port. With the repository settings, a sustained in-place command at `+0.65` rad/s writes `left=-300 right=300`. A turn in the opposite direction reverses the signs. These values are serial commands. Wheel speed and motor current depend on the firmware and drive hardware.

```bash
ros2 param get /local_costmap/local_costmap voxel_layer.z_resolution
ros2 topic info /waypoint_navigation/cmd_vel -v
```

The voxel resolution should be `0.125`. The velocity topic should show the collision monitor as a publisher and, when started, `/motor_interface` as a subscriber using `geometry_msgs/msg/Twist`.

In separate robot terminals, start these listeners before clicking an outbound point in RViz.

```bash
ros2 topic echo /clicked_point --once
ros2 topic echo /cmd_vel_smoothed
ros2 topic echo /waypoint_navigation/cmd_vel
ros2 topic echo /collision_monitor_state
```

- If the click arrives and the robot log shows a path passed to the controller, check the smoothed velocity and the Nav2 controller logs.
- If the smoothed velocity is nonzero and the final command is zero, check the reported collision monitor state and `/scan`. `invalid source` points to missing or stale scan data or an unavailable sensor transform. A stand close to the robot can also register as an obstacle.
- Once TF is updating, use an outbound waypoint off to the side in open mapped space to check the turn command with drive power off. During an in-place turn, look for near-zero `linear.x` and a sustained `angular.z` on `/waypoint_navigation/cmd_vel`. If the interface logs `300` in magnitude on both wheels and the chassis still stalls under load, check how the Arduino firmware interprets the serial commands and have the drive and drivetrain checked under load.
- If the final command is nonzero and `/motor_interface` subscribes, check the Arduino interface log for serial errors. On a stand, ICP measures the stationary chassis and Nav2 may eventually fail its progress check.
