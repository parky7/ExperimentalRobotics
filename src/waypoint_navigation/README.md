# Live RTAB-Map waypoint navigation

The Jazzy launch starts the Velodyne, RealSense, IMU filter, and RTAB-Map pipeline from `commands`, plus Nav2 and the waypoint coordinator. RTAB-Map publishes `/map` and `map → odom`. Its ICP node publishes `/icp_odom` and `odom → base_link`. Nav2 uses the live occupancy grid and `/scan` from the Velodyne point cloud converter.

## Build and launch

Run from the repository root on the ROS 2 Jazzy machine. Source any overlay where your sensor and navigation packages are installed before building.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to waypoint_navigation
source install/setup.bash
ros2 launch waypoint_navigation live_slam_navigation.launch.py \
  params_file:="$PWD/nav2_params.yaml"
```

Stop any previous mapping or navigation session before starting this launch. Motor control is off by default. With the motor drive disconnected, check that RViz shows the live map and robot pose, and that Nav2 has active lifecycle nodes. The collision monitor publishes its output on `/waypoint_navigation/cmd_vel`. The launch option `start_motor:=true` connects the included Arduino interface to that topic for a hardware run after the scan, odometry, TF, and stop behavior have been verified.

- `rviz:=false` runs headless. On the base station, open `rviz/waypoints.rviz` from this package and use the robot’s ROS domain.
- `start_mapping:=false` uses an existing stack that publishes `/map`, `/scan`, reliable odometry, and the `map → odom → base_link` transforms. Set `odom_topic:=/odom` if that stack uses `/odom`, and `use_sim_time:=true` with a simulator publishing `/clock`.
- `database_path:=/path/to/session.db` saves the RTAB-Map database to a new file or resumes an existing one. The default starts a fresh map in memory.

## Select the route in RViz

The supplied top-down view has two **Publish Point** buttons. The **Tool Properties** panel shows their topic names.

1. Wait for the live map and robot axes to appear. Click the **left Publish Point** button (`/clicked_point`), then click a free spot on the map. Repeat for each outbound waypoint. The node records home at the first dispatched goal and queues any additional clicks in order.
2. Click the **right Publish Point** button (`/turnaround_point`), then click the final outbound point. When Nav2 reports success there, the node returns through the successfully reached outbound waypoints in reverse order and finishes at the original home pose.
3. To cancel the route, call the coordinator’s service. A goal failure or cancellation clears the mission. The next valid click starts a new route from the robot’s current location.

```bash
ros2 service call /waypoint_return/cancel std_srvs/srv/Trigger '{}'
```

Goals must be in known free map cells. Nav2 plans each leg independently, so put waypoints at the corners or doorways you want to revisit. RTAB-Map loop closures can shift features relative to previously clicked map coordinates. If a stored waypoint is no longer free, the coordinator stops sending goals and clears the route.
