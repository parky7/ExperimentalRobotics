# Live RTAB-Map waypoint navigation

Use `live_slam_navigation.launch.py` for the waypoint assignment. It starts the Velodyne, RealSense, IMU filter, RTAB-Map, Nav2, and the waypoint coordinator. RTAB-Map publishes `/map` and `map → odom`. ICP publishes `/icp_odom` and `odom → base_link`. Nav2 uses the live occupancy grid and the Velodyne-derived `/scan`. The repository's `start_navigation.sh` starts a separate saved-map/AMCL procedure. The `commands` file contains earlier manual startup commands.

## Build and launch

Use the repository overlay on the robot. The parent `~/ros2_ws/install` contains an older motor binary. Physically isolate drive power and check for an existing stack before starting a new session. Coordinate any shutdown or restart with the team.

```bash
cd ~/ros2_ws/ExperimentalRobotics
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=16
colcon build --symlink-install --packages-up-to waypoint_navigation
source install/setup.bash
ros2 pkg prefix waypoint_navigation
ros2 pkg prefix motor_interface
ros2 node list --no-daemon --spin-time 3

# After confirming the stack is down and drive power is isolated
ros2 launch waypoint_navigation live_slam_navigation.launch.py \
  params_file:="$PWD/nav2_config/nav2_params.yaml" rviz:=false start_motor:=false
```

Both package prefixes should be under `ExperimentalRobotics/install`. With the motor drive disconnected, check the live map, robot pose, and active Nav2 lifecycle nodes. Obtain explicit team approval before sending a goal, enabling motors, or testing motion. In an approved interface test, `start_motor:=true` connects the Arduino interface to the collision monitor output.

- `rviz:=false` runs headless. On the base station, use the robot’s ROS domain and run the command below from the repository root.
- `start_mapping:=false` uses an existing stack that publishes `/map`, `/scan`, reliable odometry, and the `map → odom → base_link` transforms. Set `odom_topic:=/odom` if that stack uses `/odom`, and `use_sim_time:=true` with a simulator publishing `/clock`.
- `database_path:=/path/to/session.db` saves the RTAB-Map database to a new file or resumes an existing one. The default starts a fresh map in memory.
- `velodyne_yaw` defaults to `3.14159` radians, the previous run's 180° mounting transform. Supply the physically verified mounting yaw when it differs.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=16
test -r src/waypoint_navigation/rviz/waypoints.rviz && \
  rviz2 -d "$PWD/src/waypoint_navigation/rviz/waypoints.rviz"
```

With drive power off, set the RViz Fixed Frame to `base_link` and add a **LaserScan** display on `/scan` with **Best Effort** reliability. Place a visible target beyond 1 m in front, then left of the chassis. Expect it at `+X`, then `+Y`. Check the active yaw with `ros2 run tf2_ros tf2_echo base_link velodyne`. Restore the Fixed Frame to `map` before selecting waypoints.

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

## Recover from lost ICP tracking

When the robot pose goes stale, the controller stops and the coordinator logs `Localization lost`. It keeps the route, stops the active goal, and rejects new clicks. ICP keeps matching scans against its local map from the last good pose, so tracking normally returns once the robot is still. After a second of fresh poses the coordinator logs `Resuming the route` and **the robot drives again without a new click**. Cancel the route first if anyone needs to approach the robot.

If the robot pose stays frozen, tracking could not recover on its own. If the map is still valid, stop the robot and isolate drive power. In the supplied RViz layout, set Fixed Frame to **map** and use **2D Pose Estimate**. Confirm that the tool publishes to `/waypoint_return/recovery_pose`. Click the robot’s actual position and drag in the direction its chassis faces. The coordinator converts that pose into the odom frame, calls ICP’s reset service, and waits for TF newer than the reset request. Check that the scan and robot pose line up with the map before enabling drive or sending a new waypoint. This manual recovery clears the route. It requires a current `map → odom` transform and an available ICP reset service.

## Select the route in RViz

The supplied top-down view has two **Publish Point** buttons. The **Tool Properties** panel shows their topic names.

1. Wait for the live map and robot axes to appear. Click the **left Publish Point** button (`/clicked_point`), then click a free spot on the map. Repeat for each outbound waypoint. The node records home at the first dispatched goal and queues any additional clicks in order.
2. Click the **right Publish Point** button (`/turnaround_point`), then click the final outbound point. When Nav2 reports success there, the node returns through the successfully reached outbound waypoints in reverse order and finishes at the original home pose.
3. To cancel the route, call the coordinator’s service. A goal failure or cancellation clears the mission. The next valid click starts a new route from the robot’s current location.

The **Waypoints** display labels each stop: green for `Home`, blue numbers for the waypoints, and orange for `Turnaround`. The disc for the current goal is larger. The **Robot Trace** display draws where the robot has driven as a purple line, using its pose on the map at the time. Both stay visible after the robot gets home, and a new route replaces them. Canceling or failing a route clears the waypoints and leaves the trace.

These displays are part of `rviz/waypoints.rviz`. In another RViz layout, add a **MarkerArray** display on `/waypoint_return/markers` and a **Path** display on `/waypoint_return/trace`, both with **Reliable** reliability and **Transient Local** durability.

```bash
ros2 service call /waypoint_return/cancel std_srvs/srv/Trigger '{}'
```

Goals must be in known free map cells. Nav2 plans each leg independently, so put waypoints at the corners or doorways you want to revisit. RTAB-Map loop closures can shift features relative to previously clicked map coordinates. If a stored waypoint is no longer free, the coordinator stops sending goals and clears the route.

RViz clicks specify a position, including the turnaround point. The controller stops within 0.25 m of the end of the plan, and the route advances if the robot is then within 0.40 m of the requested point. Each outbound leg drives forward, or in reverse if the point is behind the robot, so it never starts with a turn of much more than 90°. The robot turns in place first when the path is more than 45° off, and finishes without a final heading adjustment.

After the turnaround point the robot retraces the route with each leg driven in the opposite direction. A leg driven forward on the way out is driven in reverse on the way back. The coordinator logs the direction of every leg, for example `Return goal at (0.00, 0.00), driving in reverse`. At a corner of more than 45° the robot turns in place by the corner angle. It finishes within the 0.25 m position tolerance without adjusting the home heading. Reverse legs use the costmap and collision monitor, and stop if the path calls for forward motion or the pose goes stale. Verify rear obstacle coverage first, because the Velodyne converter drops returns closer than 0.9 m. Start with a straight outbound leg and a turnaround point so the route home lies directly behind the robot.

To drive every leg forward and turn around instead, add `reverse_return:=false` to the launch. That return also checks the recorded home heading.

## Dock to the box

With `dock_at_turnaround:=true`, the robot docks to the brown box when it reaches the turnaround point. It stops `standoff` (8 cm, about 3 in) from the box face, waits `dock_dwell` (3 s), backs straight out by `undock_distance` (0.6 m), and then returns home through the waypoints as usual.

The camera loses the box, or its depth, in the last 20–30 cm. The `box_docker` node therefore docks in stages, standing still for every measurement:

1. It measures the box for 0.6 s and fits a line to the depth points on its face to find which way the face points.
2. It drives to 0.9 m from the face, then 0.6 m (`checkpoints`). It stops at each to measure again, which corrects the earlier, longer-range estimates.
3. It drives the rest of the way on ICP odometry alone. Every leg follows the line straight out from the face, so the robot ends square to it.
4. It checks the final distance on odometry and corrects up to twice if it is more than `final_tolerance` (3 cm) off.

The docker publishes to `/cmd_vel_nav`, so the velocity smoother and collision monitor still sit in front of the motors. The Velodyne converter drops returns within 0.9 m, so the collision monitor cannot stop the robot at the box. The docker stops and fails if the chassis does not move for 3 s while driving, if odometry stays stale for 1.5 s, or after 120 s. Nav2's `docking_server` is not used, because it needs a fresh detection on every cycle until it is docked and so fails once the camera goes blind.

### Set up

Build the perception package with the overlay and run it on a computer with a display, since it opens OpenCV windows. It now also publishes `/object_pose`, the face centre with its heading, and shows the fitted face angle in the RGB window.

```bash
colcon build --symlink-install --packages-up-to waypoint_navigation image_converter_pkg
ros2 run image_converter_pkg image_converter
```

Set the `box_docker` section of `nav2_config/nav2_params.yaml`, then restart the launch:

- `front_offset`: measure from `base_link` (the centre of the axle) to the front of the chassis.
- `checkpoints`: place the robot this far from the face, measured from `base_link`, and check that the RGB window still outlines the whole width of the box with a `Face:` angle. Raise the last checkpoint if it does not. The blind leg grows accordingly.
- `undock_distance`: back far enough for the chassis to clear the frame's floor legs before Nav2 plans the return.

### Test it

With drive power isolated, place the box 1–1.5 m in front of the robot and send a dock goal from a second terminal. Expect `Box found … ahead` in the launch output, then `Driving to 0.90 m` and commands on `/cmd_vel_nav`. With the wheels unpowered the docker stops after 3 s with `The chassis did not move`, which checks the stall stop. Ctrl+C on the goal cancels it.

```bash
ros2 action send_goal --feedback /box_docker/dock nav2_msgs/action/DockRobot \
  '{use_dock_id: false, navigate_to_staging_pose: false}'
ros2 action send_goal /box_docker/undock nav2_msgs/action/UndockRobot '{}'
```

In an approved powered test, with clear space and the physical stop in hand, repeat the dock and then the undock. The log ends with the final distance, side offset and heading, for example `Docked 0.327 m from the box face (goal 0.330 m), 0.012 m left of its centre line, turned 1.8° left of square.` Tape-measure the gap to compare. The RViz **Dock Approach** display draws the approach line and a green disc where `base_link` should stop. **Detected Box** shows what the camera sees.

| Symptom | Change |
|---|---|
| Stops short every time | Lower `stop_lead` by 0.01. |
| Coasts past and backs up | Raise `stop_lead` by 0.01. |
| `Saw the box only … times` at the last checkpoint | Raise the last checkpoint so the box stays in view. |
| `Face angle … from the line of sight` or `Face angle changed` | The face fit is unreliable. Check the `Face:` reading in the RGB window with the robot square to the box. |
| Ends off to the side of the box | Start closer to the line straight out from the face, or lower `lookahead` to rejoin it sooner. |

### Run it in a route

Launch with `dock_at_turnaround:=true`. Click the turnaround point about 1 m straight out in front of the box, with the previous waypoint further back along the same line, so the robot arrives facing the box. Docking refuses to start more than 2.5 m from the box or 0.5 m to the side of its centre line. If docking fails, the robot backs out and returns home anyway, and the log gives the reason. The cancel service also stops docking.

## Calibrate the motors

A wheel does not move until its command passes the breakaway count, and how many counts a turn needs depends on the floor. `arduino_interface` starts from these counts and then adjusts the turn until the RealSense gyro reads the requested yaw rate:

- **Driving:** `left = left_breakaway + 235 |v| − turn` and `right = right_breakaway + 200 |v| + turn`, with the signs flipped in reverse. Neither side drops below its breakaway count. The outer side gets the rest of the turn.
- **Turning in place:** each side gets its breakaway count plus the turn, in opposite directions.
- **`turn`** is `turn_gain × ω` plus a gyro correction of up to 120 counts. Without recent `/imu/data`, or with `yaw_feedback: false`, the correction is zero.

Both sides scale down together above 300, but a driving side stays at its breakaway count or above. Before the gyro correction, the values in `nav2_params.yaml` give:

| Command | Left | Right |
|---|---|---|
| Forward 0.17 m/s | 134 | 114 |
| Forward 0.12 m/s, the slowest planned speed | 122 | 104 |
| Reverse 0.17 m/s | -134 | -114 |
| Forward 0.17 m/s, turning right at 0.30 rad/s | 190 | 80 |
| Turn in place at +0.32 rad/s | -142 | 128 |

`right_breakaway` was measured driving forward. `left_breakaway` is scaled from it, and `turn_gain` is an estimate. Check them on the floor you will run on, with the team supervising, clear space around the robot, and the physical stop in hand. Start the launch with `start_motor:=true motor_log_level:=motor_interface:=debug` and send no waypoints. Publish one command at a time to the motor topic, which bypasses the collision monitor, and watch the measured speed in another terminal.

```bash
# Stop with Ctrl+C. The motors stop 0.5 s after the last message.
ros2 topic pub -r 10 /waypoint_navigation/cmd_vel geometry_msgs/msg/Twist '{angular: {z: 0.32}}'
ros2 topic pub -r 10 /waypoint_navigation/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.12}}'
ros2 topic pub -r 10 /waypoint_navigation/cmd_vel geometry_msgs/msg/Twist '{linear: {x: -0.12}}'

ros2 topic echo /icp_odom --field twist.twist
```

1. Drive at ±0.12 m/s. If a wheel does not turn, raise its breakaway by 10. If the robot lurches or runs well above 0.12 m/s, lower both.
2. Turn at ±0.32 rad/s. All four wheels should turn, and the log line `Requested v=… w=… gyro w=… trim=…` should show the gyro settling near the request within about two seconds. If the trim stays at 120 and the robot does not turn, raise `turn_gain` by 50. If it jumps at the start, lower `turn_gain` by 25.
3. If the log says `The gyro reports the opposite turn`, set `yaw_feedback: false` and check `/imu/data`. At rest its acceleration should point up.

Edit the `motor_interface` section of `nav2_params.yaml` and restart the launch after each change. These values are read at startup. Raise speed limits only after these commands match the measured motion.

## Trace a reversal

Use a second robot terminal with the same overlay and domain. Check the active configuration before interpreting velocities.

```bash
for n in controller_server planner_server bt_navigator velocity_smoother collision_monitor; do
  ros2 lifecycle get "/$n"
done
ros2 action info /navigate_to_pose
for t in /cmd_vel_nav /cmd_vel_smoothed /waypoint_navigation/cmd_vel /cmd_vel; do
  ros2 topic info "$t" -v
done
ros2 param get /bt_navigator default_nav_to_pose_bt_xml
ros2 param get /controller_server FollowPath.plugin
ros2 param get /controller_server FollowPath.primary_controller
ros2 param get /controller_server FollowPath.desired_linear_vel
ros2 param get /controller_server ReversePath.plugin
ros2 param get /velocity_smoother max_velocity
ros2 param get /velocity_smoother deadband_velocity
ros2 param get /collision_monitor cmd_vel_out_topic
```

Expect active lifecycle nodes, the `no_recovery.xml` NavigateToPose tree, and one NavigateToPose server. The controller and behavior server both have endpoints on `/cmd_vel_nav`. The smoother writes `/cmd_vel_smoothed`, and the collision monitor publishes `geometry_msgs/msg/Twist` on `/waypoint_navigation/cmd_vel`. The motor-off launch should have no motor subscriber. In an approved interface session, `ros2 node info /motor_interface` should list the monitored topic. A standalone Arduino interface uses `/cmd_vel`.

For a short shim trace, add `nav2_log_level:=controller_server:=debug` to the motor-off launch. This enables the controller's messages about rotating, failed heading lookups, and handoff. Use normal logging for performance comparisons. Start this recorder before an approved motor-off goal. In RViz select one known-free point ahead, then test a separate point requiring a turn. End the recorder with Ctrl+C in its own terminal. A stationary chassis eventually triggers the progress checker, so inspect the first commands and replans.

During alignment from rest in clear space, check `/cmd_vel_nav` for zero linear speed and angular speed in the requested direction. The controller requests ±0.32 rad/s at once. The smoother ramps to it at 0.6 rad/s², so `/cmd_vel_smoothed` starts near ±0.03 rad/s, above its 0.02 rad/s angular deadband. Compare all three velocity stages before attributing a stopped wheel to the controller.

```bash
ros2 bag record -o "/tmp/fridgebot-trace-$(date +%Y%m%d-%H%M%S)" \
  --include-hidden-topics --topics \
  /clicked_point /turnaround_point /plan /cmd_vel_nav /cmd_vel_smoothed \
  /waypoint_navigation/cmd_vel /collision_monitor_state /icp_odom /imu/data \
  /scan /tf /tf_static /rosout /navigate_to_pose/_action/status \
  /spin/_action/status /backup/_action/status
```

| First change in the trace | Follow-up |
|---|---|
| Raw `linear.x` or `angular.z` alternates | Compare path heading, robot heading, TF age, and spin/backup action status. The live shim checks the path at the measured pose timestamp, engages above 0.785 rad, and disengages at 0.25 rad. With `rotate_to_heading_once` enabled, replans to the same endpoint keep pure pursuit in control after alignment. The controller stops and retries on a pose older than `FollowPath.max_alignment_pose_age` (0.50 s), including after handoff to pure pursuit. |
| Raw command is nonzero and smoothed command is zero | Compare each axis with its smoother deadband. The repository uses `[0.05, 0.0, 0.02]`. |
| The final command drops below the smoothed command | Inspect collision-monitor state changes, scan age, footprint, and nearby returns. |
| Final Twist is steady but the wheels reverse or stall | In an approved interface session add `motor_log_level:=motor_interface:=debug`. The interface logs every completed serial write. Compare the wheel signs with physical rotation and odometry. |

Both controllers drive at 0.12 to 0.17 m/s and turn in place at 0.32 rad/s. The smoother caps the final command at ±0.25 m/s and ±0.32 rad/s. See [Calibrate the motors](#calibrate-the-motors) for the wheel counts to expect at each speed.

## Compare timing with drive power off

Start with the default `timing_trial:=baseline`. Sample on the robot at idle and during an approved motor-off goal over comparable intervals. Measure one sensor topic at a time to limit the load imposed by the measurement.

ICP odometry uses a 0.20 m voxel filter. To compare it against the previous 0.15 m filter, use `icp_voxel_size:=0.15` with the same course and launch settings. The scan used by the costmaps and collision monitor still comes directly from the Velodyne cloud. Costmaps wait up to 0.50 s for TF at the scan timestamp. The controller still stops when the robot pose exceeds its 0.50 s age limit.

```bash
for t in /velodyne_points /scan /camera/camera/imu /imu/data /icp_odom; do
  echo "$t"
  timeout -s INT 8 ros2 topic hz "$t" --window 30
  timeout -s INT 8 ros2 topic delay "$t" --window 30
done
timeout -s INT 12 ros2 run tf2_ros tf2_monitor map base_link
timeout -s INT 8 ros2 run tf2_ros tf2_echo base_link camera_imu_optical_frame
pidstat -u -r -C 'icp_odometry|rtabmap|controller_serv|realsense' 1 60
```

The VLP-16 driver expects about 9.9 scans/s. Look for continuous input, overlapping dynamic TF timestamps, and successful transforms at replans. Compare these measurements with node logs for costmap scan drops, ICP update time, and controller deadline misses. Run `pidstat` in a separate terminal across the idle-to-goal transition.

For an agreed relaunch, append one trial option to the motor-off launch command above. Use the same course and load for each comparison.

| Option | When to try it | Verify the effective value |
|---|---|---|
| `timing_trial:=icp` | Incoming clouds are timely and ICP processing accounts for the lag. ICP takes every second point before voxel filtering. Mapping and collision monitoring still receive their usual input. | `ros2 param get /rtabmap/icp_odometry scan_downsampling_step` should return `2` (repository baseline `1`). |

Return to baseline between trials. During a supervised powered comparison, verify measured forward distance and turn direction. A smoother result has fewer `base pose age` warnings, fewer wheel writes of `0,0` mid-leg, and fresh costmap scans. If input stamps are already late, investigate the sensor and clock first.

## Supervised hardware acceptance

1. **Board and stopping.** Identify the flashed Uno sketch and verify the physical stop. The repository contains a [watchdog-equipped Uno sketch](../motor_interface/firmware/robotSpeedCode/robotSpeedCode.ino) based on the robot computer's `~/Arduino/robotSpeedCode` copy. It accepts newline-terminated `left,right` at 115200 baud, drives M1 from left and M2 from negated right, and zeros both outputs after 500 ms without a complete valid frame. Building the ROS overlay does not install firmware. Verify board, shield, and polarity with the team before authorizing an upload. On a secured stand with the physical stop available, verify startup zero, commanded zero, loss of host input, and serial silence while the board stays powered. The host checks a 500 ms timeout every 150 ms; test the board timeout independently of host-generated zeros.
2. **Direction and calibration.** With drive isolated and explicit approval, roll forward a measured distance and pivot left. Odometry should advance along the starting body frame's +X and report increasing yaw. In an approved powered test, verify individual wheel direction on the stand, then measure each wheel's breakaway and sustained response under load, straight speed, turn rate, acceleration, and stopping distance. Use those measurements to set motor compensation and matching controller and smoother limits. Confirm a reduced collision-monitor command reduces ground speed.
3. **Obstacle coverage.** Measure the chassis outline against the local and global costmaps' 0.22 m radius. The upstream VLP-16 converter rejects ranges below 0.9 m; the LaserScan converter's 0.2 m minimum cannot restore those returns. With drive isolated, place targets at several heights and distances around the chassis and inspect both costmaps. Resolve gaps within the measured stopping envelope before floor navigation.
4. **Route.** With the team supervising and motion explicitly approved, test straight, left, and right goals and check cancellation and stopping. Mark the starting position and heading, then run `A → B → turnaround → B → A → home`. Check for stable progress, correct leg order, and physical return within 0.40 m of home. A failed or canceled leg should clear the remaining route.
