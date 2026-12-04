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

The **Waypoints** display shows accepted clicks in cyan, with the turnaround point in orange and a larger marker on the active waypoint. The markers stay visible when RViz connects after a click and clear when the route returns home, is canceled, or fails. In an existing RViz layout, add a **MarkerArray** display on `/waypoint_return/markers` with **Reliable** reliability and **Transient Local** durability.

```bash
ros2 service call /waypoint_return/cancel std_srvs/srv/Trigger '{}'
```

Goals must be in known free map cells. Nav2 plans each leg independently, so put waypoints at the corners or doorways you want to revisit. RTAB-Map loop closures can shift features relative to previously clicked map coordinates. If a stored waypoint is no longer free, the coordinator stops sending goals and clears the route.

Clicked waypoints finish when the robot enters the `bt_navigator.goal_reached_tol` radius of 0.25 m. The final return leg uses `general_goal_checker` to reach the recorded home position and heading. A single click on `/clicked_point` drives one leg and waits for another click. The orange turnaround click starts automatic return once reached.

## Tune the drive commands

The settings in `nav2_config/nav2_params.yaml` are starting values for this chassis. Tune the limits with the lab team using measured wheel response in both directions.

| Setting | Effect |
| --- | --- |
| `motor_interface.min_drive_wheel_command` | 80 Arduino counts on the lower-commanded wheel during straight motion. This is the measured forward minimum. Reverse uses the same value. |
| `motor_interface.min_pivot_wheel_command` | 100 counts on the lower-commanded wheel during an in-place turn in either direction. Replace this trial value with the measured minimum that starts both sides from rest under load. |
| `FollowPath.vx_max`, `vx_min`, `wz_max` | The controller and velocity smoother allow ±1.05 m/s and ±1.10 rad/s. These command limits reach the bridge’s 300-count ceiling with the default trims. Ground speed depends on the hardware. |
| `FollowPath.rotate_to_heading_angular_vel` | The Rotation Shim's in-place turn target is 0.85 rad/s. `max_angular_accel` controls its ramp. `behavior_server.min_rotational_vel` applies to the separate `Spin` behavior. |
| `velocity_smoother.deadband_velocity` | The smoother zeros each axis below 0.05 m/s or 0.05 rad/s in magnitude. Values are ordered `[linear.x, linear.y, angular.z]`. |
| `motor_interface.left_turn_scale`, `right_turn_scale` | Adjust the angular contribution to the left or right wheels. Both start at 1.0. If the right side still runs faster during an in-place turn, reduce `right_turn_scale` and relaunch. |

The live launch sends `/cmd_vel_smoothed` through `/drive_command_filter`, then feeds `/waypoint_navigation/drive_request` to the collision monitor. With default trims, a small accepted forward request produces wheel commands of `94,80` in clear space. A small counterclockwise pivot produces `-100,100`. On arcs, both components scale together so the inside wheel can slow or stop. The filter respects the velocity limits loaded at launch and passes a zero request through. The collision monitor has the final say and can reduce either motion below the minimum or stop it. The Arduino interface sends that final command at 20 Hz.

The local and global inflation radius is 0.50 m and the configured robot footprint radius is 0.22 m. The progress checker counts either 0.15 m of translation or about 14° of rotation toward its 10-second progress deadline.

After syncing the changes to the robot, rebuild with `colcon build --symlink-install --packages-up-to waypoint_navigation` and source the overlay again. Verify `ros2 pkg prefix nav2_rotation_shim_controller` finds the Jazzy plugin before relaunching.

Check the active settings from a second robot terminal with drive power off.

```bash
ros2 param get /controller_server FollowPath.vx_max
ros2 param get /controller_server FollowPath.wz_max
ros2 param get /controller_server FollowPath.rotate_to_heading_angular_vel
ros2 param get /velocity_smoother max_velocity
ros2 param get /velocity_smoother deadband_velocity
ros2 param get /drive_command_filter min_drive_wheel_command
ros2 param get /drive_command_filter min_pivot_wheel_command
ros2 topic echo /waypoint_navigation/drive_request
ros2 topic echo /waypoint_navigation/cmd_vel
```

The smoother should report `[1.05, 0.0, 1.1]` for `max_velocity`. Check the final command while sending and canceling a waypoint. If a single cyan waypoint is approached repeatedly, compare `/waypoint_navigation/cmd_vel` against `ros2 run tf2_ros tf2_echo map base_link` and check that the estimated pose enters the waypoint radius.

## Check a waypoint that produces no motion

Keep physical motor drive power off while checking ROS commands. You can keep the Arduino connected by USB. To check the Arduino connection from ROS, add `start_motor:=true` to the robot launch and look for `Motor Interface Started` or a `/dev/ttyACM0` error.

Add `motor_log_level:=debug` to see the signed wheel commands that the interface writes to the serial port. With the turn scales at 1.0, a sustained in-place command at `+0.85` rad/s writes `left=-237 right=237`. A turn in the opposite direction reverses the signs. These are serial commands. Wheel speed and motor current depend on the firmware and drive hardware.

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
- Once TF is updating, use an outbound waypoint off to the side in open mapped space to check the turn command with drive power off. During an in-place turn, look for near-zero `linear.x` and a sustained `angular.z` on `/waypoint_navigation/cmd_vel`. If the serial commands match the expected values but the chassis stalls under load, have the lab team check how the Arduino firmware and motors respond in both turn directions.
- If the final command is nonzero and `/motor_interface` subscribes, check the Arduino interface log for serial errors. On a stand, ICP measures the stationary chassis and Nav2 may eventually fail its progress check.
