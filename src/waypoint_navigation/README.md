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
- `velodyne_yaw` defaults to `3.14159` radians, the previous run's 180° mounting transform. It must match the LiDAR's physical mount; see [Check which end is the front](#check-which-end-is-the-front).
- `reverse_return:=false dock_at_turnaround:=false` drives every leg forward and skips docking. Use these for the first runs of a route.
- `lidar_only_mapping:=true` maps with the Velodyne alone. Compare `/icp_odom` and `map → base_link` delay against the default if RGB-D sync seems to hold poses back. The RealSense still runs for the gyro.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=16
test -r src/waypoint_navigation/rviz/waypoints.rviz && \
  rviz2 -d "$PWD/src/waypoint_navigation/rviz/waypoints.rviz"
```

### Check which end is the front

Nav2 always drives toward `base_link` `+X`. The front is the RealSense end, because `camera_mount` places the camera 0.15 m along `+X` and docking drives toward what it sees. Two independent settings must agree with that end:

- `velodyne_yaw` (launch argument) says which way the LiDAR faces. It decides where the map appears around `base_link`, so it decides which end Nav2 treats as the front. It cannot change which way the wheels turn.
- `reverse_drive` (the `motor_interface` section of `nav2_params.yaml`) says which way the motors drive for a forward command. Use it, not the Arduino sketch: inverting both motors there also reverses every turn.

If only one of them is wrong, the robot believes it is reversing while it drives forward. It turns away from each waypoint and then drives away from it. If both are wrong, the robot reaches waypoints, but it treats the end without the camera as the front: it turns 180° before a waypoint straight ahead of the camera and then drives there backwards. Docking and the RealSense part of the map face the wrong way too.

1. **LiDAR, drive power off.** Set the RViz Fixed Frame to `base_link` and add a **LaserScan** display on `/scan` with **Best Effort** reliability. Place a visible target 1.5 m in front of the camera, then to the left of the chassis. Expect it at `+X`, then `+Y`. If the target appears at `−X` and `−Y`, change `velodyne_yaw` (`0.0` ↔ `3.14159`) and check again. Confirm the active value with `ros2 run tf2_ros tf2_echo base_link velodyne`. If you edit the default in the launch file, rebuild, because the installed copy is the one that runs.
2. **Wheels, lab staff only.** With the chassis on blocks so the wheels cannot touch the floor, send 0.05 m/s forward on `/cmd_vel_nav` for 1 s. Both wheels must turn so that the robot would move toward the camera. If they turn the other way, set `reverse_drive: true` and repeat. Then send 0.25 rad/s: facing the way the camera looks, the right wheel must turn forward and the left wheel backward. If the wheels turn the opposite way, stop and report it, because the gyro correction would then fight every turn.

Restore the Fixed Frame to `map` before selecting waypoints.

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

When the robot pose goes stale, the controller stops and the coordinator logs `Localization lost`. It keeps the route, stops the active goal, and rejects new clicks. ICP keeps matching scans against its local map from the last good pose, so tracking normally returns once the robot is still. After a second of fresh poses the coordinator logs `Localization recovered, but the route stays stopped`. **The robot does not move again by itself.** Check that the scan and robot pose line up with the map, then resume or cancel the route:

```bash
ros2 service call /waypoint_return/resume std_srvs/srv/Trigger '{}'
ros2 service call /waypoint_return/cancel std_srvs/srv/Trigger '{}'
```

Resume is refused while the pose is still stale.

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

RViz clicks specify a position, including the turnaround point. The controller stops once `base_link` is within 0.20 m of the point, which is the disc drawn in RViz, and the route advances if the robot is then within 0.30 m of it (`goal_reached_tol`). If the robot drives past a point beside the disc instead, the coordinator counts it as reached once `base_link` crosses the line through the point square to the leg, up to 0.35 m to the side (`pass_corridor`). It logs `Drove past …` and starts the next leg instead of turning back. Home is excluded, and so are reverse legs. The coordinator sends the next leg once the robot has stood still for 0.6 s (`settle_time`), or after 4 s (`settle_timeout`) with a warning. Each outbound leg drives forward, or in reverse if the point is behind the robot, so it never starts with a turn of much more than 90°. The robot turns in place first when the path is more than 45° off, until it is within 0.15 rad of the path. It turns in place again whenever the point it steers for is more than 0.3 rad off, and finishes without a final heading adjustment.

After the turnaround point the robot retraces the route with each leg driven in the opposite direction. A leg driven forward on the way out is driven in reverse on the way back. The coordinator logs the direction of every leg, for example `Return goal at (0.00, 0.00), driving in reverse`. At a corner of more than 45° the robot turns in place by the corner angle. It finishes within 0.20 m of each point without adjusting the home heading. Reverse legs use the costmap and collision monitor, and stop if the path calls for forward motion or the pose goes stale. Verify rear obstacle coverage first, because the Velodyne converter drops returns closer than 0.9 m. Start with a straight outbound leg and a turnaround point so the route home lies directly behind the robot.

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

The detector only accepts a brown region whose size, measured at its depth, matches the box face: 41.5 cm across and 33 cm tall by default, within 25 %. Among those it picks the closest match, not the largest region. The whole width must be in view. The bottom of the face may be out of view close up. The RGB window outlines rejected regions in dark red and labels the accepted one `Box W x H m at D m`. Without a match the node logs the largest rejected region about every 2 s, for example `No brown region matches the 0.415 x 0.330 m box. Largest: 0.62 x 0.20 m at 1.30 m, fill 0.45`. Adjust with `--ros-args -p name:=value`:

- `box_width`, `box_height`: the face the robot docks to. Swap them if it docks to the 33 cm side.
- `size_tolerance` (0.25): the largest relative error in either dimension. A face seen at an angle measures wider, because a side of the box shows too.
- `min_fill` (0.6): the share of its bounding rectangle a region must fill. A box face is solid; most noise is ragged.
- `depth_gate` (0.15 m): each region keeps only pixels within this distance of its own depth, so the box splits from dark things behind or below it. In the 2026-12-08 box-views bag this raised detection from 8 % to 100 % of frames at 2 m and from 59 % to 100 % at 1.5 m, with no detections when the box was out of view. 0 turns it off.
- The colour range only covers the dark brown inside the yellow border, which measured 0.37–0.38 × 0.28–0.29 m on the test panel. That is within the 25 % tolerance of 0.415 × 0.33 m.
- `hsv_low` ([0, 35, 15]), `hsv_high` ([25, 255, 95]): the brown colour range as OpenCV hue (0–180), saturation and value.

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

## Speed and stopping

The robot has tipped while stopping. The speeds below follow the 2026-12-08 `drive_steps` measurements (see [Calibrate the motors](#calibrate-the-motors)): the robot stalls below about 0.10 m/s, so nothing asks for less. Stopping and turning are still simulation-only until lab staff measure them (see [Measurements for lab staff](#measurements-for-lab-staff)).

| Stage | Setting in `nav2_params.yaml` |
|---|---|
| Cruise | 0.12 m/s (`desired_linear_vel`, both controllers) |
| Approach | Slows over the last 0.6 m of path (`approach_velocity_scaling_dist`) to 0.10 m/s (`min_approach_linear_velocity`, equal to `regulated_linear_scaling_min_speed`) |
| Turn in place | 0.25 rad/s in the rotation shim, pure pursuit and the behavior server |
| Velocity smoother | ±0.12 m/s and ±0.25 rad/s. Speeds up at 0.10 m/s² and 0.30 rad/s², slows at 0.15 m/s² and 0.40 rad/s². Deadband 0.01 m/s and 0.02 rad/s. Open loop. |
| Arrival | The controller stops within 0.20 m of the point (the RViz disc), or the coordinator moves on once the robot has driven past it no more than 0.35 m to the side. The next leg waits until the robot has stood still for 0.6 s. |

Keep cruise ≥ the regulated minimum = the approach floor ≥ `breakaway_speed` (0.08 m/s) > the smoother's linear deadband, and the floor at or above the slowest speed the robot holds (about 0.10 m/s). The earlier values broke each of these:

- The regulated minimum of 0.12 m/s was above the 0.085 m/s cruise.
- The 0.06 m/s approach floor sat just above a 0.05 m/s deadband, so a slowing command fell from 0.05 m/s straight to zero.
- The shim's 0.32 rad/s turn met a smoother cap of +0.15/−0.32 rad/s, so left and right turns ran at different rates.

Planned stops come from the controller and smoother. The collision monitor comes after them, only ever lowers the command, and its stop reaches the Arduino at once.

**Stopping budget.** From the 0.10 m/s floor, the smoother reaches zero in 0.67 s, covering about 0.033 m; on the floor friction stops the wheels sooner, once the effort drops below about 31 counts. Pose delay adds about 0.3 s × 0.10 m/s = 0.03 m: ICP runs every 0.1 s and arrives about 0.12 s late, then the 20 Hz controller, smoother and motor loop each add a step. With margin that is about 0.08 m, inside the 0.20 m tolerance, so the robot stops short of the point instead of past it: 0.05–0.11 m short in the simulator. On the floor, 0.08 m was tighter than the robot tracked: it passed beside points and looped back to them. Before raising cruise or the floor, measure the deceleration and delay, and lengthen the approach or widen the tolerance to match.

**Simulator.** `tools/route_sim/route_sim.py` checks these settings without ROS or hardware. It re-implements the Nav2 controller, rotation shim, smoother, collision monitor and goal checker, and compiles the real `motor_loop.hpp` against a simple model of each drive side. The model includes breakaway and its calibration error, drivetrain lag, ICP delay and gyro feedback. It reports peak speed, cruise variation, acceleration and deceleration, distance past each waypoint, final error and settle time. It covers straight legs, short legs, left and right turns, a tight corner, the full return, an obstacle stop and stale localization. Its nominal chassis matches the calibration exactly; the second table uses the 2026-12-08 measurements (starts at about 38 counts, rolls at 18 + 170 × speed). Turning in place and lag are assumptions.

```bash
python3 -m venv /tmp/route-sim && /tmp/route-sim/bin/pip install pyyaml
/tmp/route-sim/bin/python tools/route_sim/route_sim.py --seeds 10 --sensitivity
```

## Calibrate the motors

Without wheel encoders, `arduino_interface` sets each wheel's effort from a model of the drivetrain and never sees the wheel speed. The robot drives at the requested speed only if that model matches the chassis. The usable band is narrow: on the lab floor the robot does not hold any speed below about 0.10 m/s, so the speed depends heavily on the breakaway values.

Before the gyro correction:

- **Driving:** each side gets `breakaway + counts_per_mps × |v|`, signed for the direction of travel. Below `breakaway_speed` the breakaway term shrinks in proportion, so a stop ramps the effort to zero instead of dropping it from breakaway in one step. Above the speed at which a side reaches 300 counts, both sides hold that speed.
- **Steering while driving** moves counts above breakaway from the inner side to the outer side, never more than the inner side has. The pair never adds up to more than straight driving at the same speed, so steering cannot surge the robot. A sharper turn is cut, and the controller turns in place instead.
- **Turning in place:** each side gets its turn breakaway (`left_turn_breakaway`, `right_turn_breakaway`, separate from driving because skid steering needs far more) plus its share of `turn_gain × ω`, in opposite directions, with the same ramp below `breakaway_turn_rate`. A side's share follows its `counts_per_mps`, so both sides change speed by the same amount and the robot does not creep.
- **Gyro correction:** the RealSense gyro trims the turn until `/imu/data` reads the requested yaw rate. The trim is at most `max_drive_trim` (40) counts while driving and `max_turn_trim` (120) turning in place. It stops growing while a turn is cut. It restarts after every stop, reversal, or change between driving and turning, and whenever `/imu/data` is more than 0.2 s old.
- **Handoff:** between turning in place and driving, both sides stop until the gyro reads below `settled_yaw_rate` (0.05 rad/s), for at most `turn_handoff` (0.4 s).
- **Stops:** a zero or non-finite command, including a collision-monitor stop, is written to the Arduino at once. After 0.5 s without a command the host writes zeros. The Uno sketch zeros its outputs after 0.5 s without a valid line.

| Command | Left | Right |
|---|---|---|
| Forward 0.12 m/s, cruise | 43 | 43 |
| Forward 0.10 m/s, approach floor | 41 | 41 |
| Forward 0.04 m/s, while stopping | 19 | 19 |
| Reverse 0.12 m/s | -43 | -43 |
| Forward 0.12 m/s, asked to turn right at 0.25 rad/s (turn cut) | 56 | 30 |
| Turn in place at +0.25 rad/s | -138 | 128 |
| Turn in place at +0.03 rad/s | -30 | 27 |

Whole-number parameter values are accepted. Edit the `motor_interface` section of `nav2_params.yaml` and restart the launch after each change. These values are read at startup.

### Measurements for lab staff

Powered runs are for the lab instructor or qualified lab staff, after the checks in [Supervised hardware acceptance](#supervised-hardware-acceptance). Command the robot through `/cmd_vel_nav`, never the motor topic, so the smoother's limits and the collision monitor stay in front of the wheels. Send no waypoints at the same time, or the controller publishes there too. Add `motor_log_level:=motor_interface:=debug` to log every count written, and record with the trace recorder under [Trace a reversal](#trace-a-reversal).

```bash
# Ctrl+C stops publishing. The smoother ramps to zero 1 s later (velocity_timeout).
ros2 topic pub -r 10 /cmd_vel_nav geometry_msgs/msg/Twist '{linear: {x: 0.05}}'
```

#### Breakaway and rolling counts with `drive_steps`

The 2026-12-08 floor trials drove at 0.5–0.7 m/s for 0.05–0.08 m/s commands: the old 100/90-count breakaway was far above what this floor needs. Repeat this whenever the floor, payload or battery changes. Start the stack with the motor node off, then run the motor node yourself in calibration mode, where each command becomes 1000 × speed counts on both sides:

```bash
ros2 launch waypoint_navigation live_slam_navigation.launch.py \
  params_file:="$PWD/nav2_config/nav2_params.yaml" start_motor:=false
# Second terminal:
ros2 run motor_interface arduino_interface --ros-args \
  --params-file nav2_config/nav2_params.yaml --params-file nav2_config/drive_calibration.yaml \
  -r cmd_vel:=/waypoint_navigation/cmd_vel
# Third terminal:
tools/record_trial.sh route drive-steps
# Fourth terminal, with 3 m clear ahead and the physical stop in hand:
python3 tools/drive_steps.py
```

`drive_steps.py` refuses to run unless the motor node is in calibration mode. It starts at 21 counts and adds 5 every 3 s until `/icp_odom` shows the robot rolling, holds that for 3 s to measure the speed, then steps down until it stops. It sends zero and prints a table when done, after 2 m, after 120 s, when odometry goes stale, or on Ctrl+C. Repeat with `--reverse`. Then stop the calibration-mode motor node; never navigate with it.

Results on 2026-12-08 (lab floor, both sides together; the reverse bag was empty, so reverse is from the printed table):

| Counts | From rest | Rolling, stepping down |
|---|---|---|
| 21, 26, 31 | No motion | 31: slows to a stop over 3 s; 26: stops |
| 36 | Started once (lurched to 0.10 m/s, then slowed to a stop), not the second time | 0.10–0.11 m/s, steady |
| 41 | Started | 0.12–0.14 m/s |
| 46 | Started in reverse (0.23 m/s) | |
| about 100 | | 0.5 m/s (earlier motor-step bags) |

Rolling counts fit about 18 + 170 × speed above 0.10 m/s. Nothing slower holds. `nav2_params.yaml` uses breakaway 30 and 110 counts per m/s, which gives 41–43 counts across the controllers' 0.10–0.12 m/s band (enough to start from rest) and runs at about 0.13–0.15 m/s. If the robot hesitates to start, especially in reverse, raise both breakaways by 3 to 5.

Start at the lowest speeds. Record each value, the floor surface, and the payload:

1. **Breakaway:** the counts at which the robot starts rolling from rest, forward and reverse, stepping the command up by 0.005 m/s every 3 s.
2. **Rolling friction:** the counts at which a rolling robot stops when the command steps down. Report it if it is clearly below breakaway: the model then overspeeds. In the simulator, 10 % lower gives three times the cruise speed and 1.6 m/s² stops.
3. **Slope:** the `/icp_odom` speed at 0.05, 0.08 and 0.10 m/s commands, which gives `counts_per_mps`. Earlier values differ almost fourfold: 235 and 200, then 63 and 49.
4. **Straight-line drift** with `yaw_feedback: false`, which shows the left/right imbalance.
5. **Turn:** the yaw rate turning in place at 0.10 and 0.25 rad/s with `yaw_feedback: false`, which gives `turn_gain`. `turn_gain` divided by the mean `counts_per_mps` acts as half the track: now 1.4 m, where about half the wheel spacing times the skid factor is expected. It sets how sharply the robot can steer while driving.
6. **Response and stopping:** the time to reach a steady speed after a step, the deceleration, and the stopping distance after a zero command from 0.05 and 0.08 m/s. Repeat with a collision-monitor stop. Check the robot's stability while stopping.
7. **Odometry:** `/icp_odom` rate, delay and gaps, `map → base_link` age, and whether the `/icp_odom` twist matches the change in pose. See [Compare timing with drive power off](#compare-timing-with-drive-power-off).
8. **Footprint and LiDAR:** see item 3 of [Supervised hardware acceptance](#supervised-hardware-acceptance).

Then set the calibration, rerun the simulator with the new values, and raise speeds only once the commanded and measured motion agree.

## Record a trial

`tools/record_trial.sh` records a bag for offline tuning, with the parameters the nodes are actually running and the git version. Start it in a second terminal once the launch is up, then run the trial; Ctrl+C stops it. Use `sensors` with drive power off, `route` for waypoint runs and `dock` for docking. `dock` adds the camera images, about 10 MB/s, so keep those trials short. Each trial goes to `~/fridgebot_trials/<time>-<label>/`.

```bash
tools/record_trial.sh route straight-3m
```

For results from full runs, use `run`. It records about 25 KB/s instead of several MB/s: TF, `/rosout`, ICP odometry, the velocity commands, the box pose and the goal states, with no LiDAR, camera or IMU streams. That is enough to measure how close the robot came to each goal, how docking ended, its speed and coasting, and ICP's time per scan. Press Ctrl+C once when the run ends and keep the launch running: the script then saves the final map as `map.pgm` and `map.yaml` in the trial folder.

```bash
tools/record_trial.sh run full-run-8
```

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

During alignment from rest in clear space, check `/cmd_vel_nav` for zero linear speed and angular speed in the requested direction. The controller requests ±0.25 rad/s at once. The smoother ramps to it at 0.3 rad/s², so `/cmd_vel_smoothed` stays zero for one 50 ms step, inside its 0.02 rad/s angular deadband, then reads ±0.03 rad/s. Compare all three velocity stages before attributing a stopped wheel to the controller.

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
| Raw `linear.x` or `angular.z` alternates | Compare path heading, robot heading, TF age, and spin/backup action status. The live shim checks the path at the measured pose timestamp, engages above 0.785 rad, and disengages at 0.15 rad. Pure pursuit turns in place itself when its carrot is more than 0.3 rad off. With `rotate_to_heading_once` enabled, replans to the same endpoint keep pure pursuit in control after alignment. The controller stops and retries on a pose older than `FollowPath.max_alignment_pose_age` (0.50 s), including after handoff to pure pursuit. |
| Raw command is nonzero and smoothed command is zero | Compare each axis with its smoother deadband. The repository uses `[0.01, 0.0, 0.02]`. |
| The final command drops below the smoothed command | Inspect collision-monitor state changes, scan age, footprint, and nearby returns. |
| Final Twist is steady but the wheels reverse or stall | In an approved interface session add `motor_log_level:=motor_interface:=debug`. The interface logs every completed serial write. Compare the wheel signs with physical rotation and odometry. |

Both controllers cruise at 0.12 m/s, slow to 0.10 m/s over the last 0.6 m, and turn in place at 0.25 rad/s. The smoother caps the final command at ±0.12 m/s and ±0.25 rad/s. See [Speed and stopping](#speed-and-stopping), and [Calibrate the motors](#calibrate-the-motors) for the wheel counts to expect at each speed.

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

1. **Board and stopping.** Identify the flashed Uno sketch and verify the physical stop. The repository contains a [watchdog-equipped Uno sketch](../motor_interface/firmware/robotSpeedCode/robotSpeedCode.ino) based on the robot computer's `~/Arduino/robotSpeedCode` copy. It accepts newline-terminated `left,right` at 115200 baud, drives M1 from left and M2 from negated right, and zeros both outputs after 500 ms without a complete valid frame. Building the ROS overlay does not install firmware. Verify board, shield, and polarity with the team before authorizing an upload. On a secured stand with the physical stop available, verify startup zero, commanded zero, loss of host input, and serial silence while the board stays powered. The host checks a 500 ms timeout every 50 ms; test the board timeout independently of host-generated zeros.
2. **Direction and calibration.** With drive isolated and explicit approval, roll forward a measured distance and pivot left. Odometry should advance along the starting body frame's +X and report increasing yaw. In an approved powered test, verify individual wheel direction on the stand (see [Check which end is the front](#check-which-end-is-the-front)), then measure each wheel's breakaway and sustained response under load, straight speed, turn rate, acceleration, and stopping distance. Use those measurements to set motor compensation and matching controller and smoother limits (see [Measurements for lab staff](#measurements-for-lab-staff)). Confirm a reduced collision-monitor command reduces ground speed.
3. **Obstacle coverage.** Measure the chassis outline and replace the 0.22 m `robot_radius` with that footprint in both costmaps; the collision monitor follows the local costmap's published footprint. The upstream VLP-16 converter rejects ranges below 0.9 m; the LaserScan converter's 0.2 m minimum cannot restore those returns. The lowest VLP-16 beam points 15° down from 0.8 m, so it reaches the floor only about 3 m out. In the simulator, an obstacle that first appears inside 0.9 m is hit: the collision monitor never sees it. With drive isolated, place targets at several heights and distances around the chassis, including thin ones such as chair legs. Inspect both costmaps and `/collision_monitor_state`, which needs 6 points inside its zone. Verify the Velodyne mounting yaw (`velodyne_yaw`) with the targets. Resolve gaps within the measured stopping envelope before floor navigation; until then they are hardware blockers.
4. **Route.** With the team supervising and motion explicitly approved, test straight, left, and right goals and check cancellation and stopping. Mark the starting position and heading, then run `A → B → turnaround → B → A → home`. Check for stable progress, correct leg order, and physical return within 0.40 m of home. A failed or canceled leg should clear the remaining route.
