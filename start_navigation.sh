#!/usr/bin/env bash
# VICTOR Lab ROS 2 Jazzy navigation startup, reconstructed from 12 screenshots.
# This script starts ROS processes, not a navigation goal or a motor-enable signal.
# The saved configuration still needs validation before physical autonomous driving.
set -eo pipefail

usage() {
  cat <<'HELP'
Usage: ./start_navigation.sh [--no-camera] [--no-rviz] [--with-motor-interface]
  Default: LiDAR, TF, RealSense, IMU, ICP, LaserScan, localization, RViz2, Nav2.
  --no-camera             Skip RealSense, camera TF and Madgwick filter.
  --no-rviz               Use RViz2 already running on the base station.
  --with-motor-interface  Offer to start Arduino interface AFTER navigation checks.
                          Physical motor power must remain disabled for diagnosis.
  --help                  Show this message.
Environment overrides:
  MAP_FILE, PARAMS_FILE, WORKSPACE, ROS_DOMAIN_ID (preserved, not forced).
Cancel any existing navigation goals and physically disable the motor drive before
running. Ctrl+C stops the processes started here; it is NOT an emergency stop.
HELP
}
RUN_CAMERA=1; RUN_RVIZ=1; RUN_MOTOR=0
for arg in "$@"; do
  case "$arg" in
    --no-camera) RUN_CAMERA=0 ;;
    --no-rviz) RUN_RVIZ=0 ;;
    --with-motor-interface) RUN_MOTOR=1 ;;
    --help|-h) usage; exit 0 ;;
    *) echo "Unknown option: $arg" >&2; usage >&2; exit 2 ;;
  esac
done

WORKSPACE="${WORKSPACE:-$HOME/ros2_ws}"
MAP_FILE="${MAP_FILE:-$HOME/maps/map_2.yaml}"
PARAMS_FILE="${PARAMS_FILE:-$HOME/ros2_ws/ExperimentalRobotics/nav2_config/nav2_params.yaml}"
[[ -r /opt/ros/jazzy/setup.bash ]] || { echo 'ROS 2 Jazzy is not installed.' >&2; exit 1; }
source /opt/ros/jazzy/setup.bash
if [[ -r "$WORKSPACE/install/setup.bash" ]]; then
  source "$WORKSPACE/install/setup.bash"
elif (( RUN_MOTOR )); then
  echo "Cannot source $WORKSPACE/install/setup.bash" >&2; exit 1
fi
set -u

[[ -r "$MAP_FILE" && -r "$PARAMS_FILE" ]] || {
  echo "Missing map or parameters: $MAP_FILE / $PARAMS_FILE" >&2; exit 1;
}
# Verify the map image referenced by the YAML and check the expected packages.
python3 - "$MAP_FILE" <<'PY'
import pathlib, sys, yaml
p = pathlib.Path(sys.argv[1])
data = yaml.safe_load(p.read_text())
image = p.parent / data['image']
if not image.is_file():
    sys.exit(f'Map image missing: {image}')
print(f'Map image: {image}')
PY
packages=(velodyne_driver velodyne_pointcloud tf2_ros rtabmap_odom pointcloud_to_laserscan nav2_bringup)
if (( RUN_CAMERA )); then packages+=(realsense2_camera imu_filter_madgwick); fi
if (( RUN_RVIZ )); then packages+=(rviz2); fi
if (( RUN_MOTOR )); then packages+=(motor_interface); fi
for pkg in "${packages[@]}"; do
  ros2 pkg prefix "$pkg" >/dev/null || { echo "Missing ROS package: $pkg" >&2; exit 1; }
done

LOG_DIR="$HOME/navigation_logs/$(date +%Y%m%d-%H%M%S)-$$"
mkdir -p "$LOG_DIR"
# Lock out another local instance. Never kill unrelated ROS nodes automatically.
exec 9>"$HOME/navigation_logs/.startup.lock"
flock -n 9 || { echo 'Another startup script is running.' >&2; exit 1; }
ln -sfn "$LOG_DIR" "$HOME/navigation_logs/latest"
declare -a PIDS=() NAMES=()
cleanup() {
  local rc=$?
  trap - EXIT INT TERM
  echo; echo 'Stopping this session. Keep physical motor power disabled.'
  for (( i=${#PIDS[@]}-1; i>=0; i-- )); do
    kill -INT -- "-${PIDS[i]}" 2>/dev/null || true
  done
  for (( n=0; n<8; n++ )); do
    local alive=0
    for p in "${PIDS[@]}"; do
      if kill -0 -- "-$p" 2>/dev/null; then alive=1; fi
    done
    (( alive )) || break
    sleep 1
  done
  for p in "${PIDS[@]}"; do kill -TERM -- "-$p" 2>/dev/null || true; done
  sleep 1
  for p in "${PIDS[@]}"; do kill -KILL -- "-$p" 2>/dev/null || true; done
  wait 2>/dev/null || true
  echo "Logs: $LOG_DIR"
  exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

fail() { echo "ERROR: $*" >&2; echo "Logs: $LOG_DIR" >&2; exit 1; }
start() {
  local name="$1"; shift
  echo "Starting $name ..."
  # Independent process groups allow launch children to be stopped together.
  # Close the lock descriptor in children so only the parent holds the lock.
  setsid "$@" 9>&- >"$LOG_DIR/$name.log" 2>&1 &
  PIDS+=("$!"); NAMES+=("$name")
  sleep 1
  if ! kill -0 "${PIDS[-1]}" 2>/dev/null; then
    tail -30 "$LOG_DIR/$name.log" >&2 || true
    fail "$name exited during startup."
  fi
}
check_children() {
  local i
  for i in "${!PIDS[@]}"; do
    # Closing RViz should not unexpectedly stop the robot-side ROS stack.
    [[ "${NAMES[i]}" == rviz ]] && continue
    if ! kill -0 "${PIDS[i]}" 2>/dev/null; then
      tail -25 "$LOG_DIR/${NAMES[i]}.log" >&2 || true
      fail "${NAMES[i]} exited. Physically disable motor power before troubleshooting."
    fi
  done
}
check_topic() {
  local topic="$1"; shift
  local i
  echo "Waiting for $topic ..."
  for i in 1 2 3; do
    check_children
    if timeout --signal=INT --kill-after=2s 10s ros2 topic echo "$topic" --once "$@" >"$LOG_DIR/check_${topic//\//_}.log" 2>&1; then
      cat "$LOG_DIR/check_${topic//\//_}.log"
      return 0
    fi
    sleep 1
  done
  fail "No message on $topic. Check sensor power, network, QoS and the relevant log."
}
check_active() {
  local node="$1" output i
  for i in {1..15}; do
    check_children
    output=$(timeout --signal=INT --kill-after=1s 3s ros2 lifecycle get "$node" 2>&1) || true
    if grep -qF 'active [3]' <<<"$output"; then
      echo "$node: active [3]"; return 0
    fi
    sleep 1
  done
  fail "$node did not become active. Last response: $output"
}
check_tf() {
  local parent="$1" child="$2" path="$LOG_DIR/tf_${1}_${2}.log"
  echo "Checking TF $parent -> $child ..."
  # tf2_echo runs continuously; a timeout is normal. Require actual TF output.
  timeout --signal=INT --kill-after=2s 8s ros2 run tf2_ros tf2_echo "$parent" "$child" >"$path" 2>&1 || true
  grep -q 'Translation:' "$path" || { cat "$path" >&2; fail "Missing TF $parent -> $child"; }
  echo "TF $parent -> $child available (latest transform only; freshness not validated)."
}

# Detect already-running hardware/TF/Nav2 nodes to avoid competing publishers.
existing=$(timeout --kill-after=2s 12s ros2 node list) || fail 'Could not query ROS graph.'
if grep -Eq '/(velodyne_driver_node|velodyne_transform_node|velodyne_pointcloud|icp_odometry|pointcloud_to_laserscan|amcl|map_server|planner_server|controller_server|bt_navigator|collision_monitor|velocity_smoother|motor_interface|arduino_interface_node|static_transform_publisher[^/[:space:]]*|robot_state_publisher|imu_filter_madgwick|camera)([[:space:]]|$)' <<<"$existing"; then
  printf '%s\n' "$existing" >&2
  fail 'Existing hardware, TF or navigation nodes detected. Stop the old session first; no existing nodes were killed.'
fi

echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0 (default)}"
echo "Map: $MAP_FILE"
echo "Parameters: $PARAMS_FILE"
echo "Logs: $LOG_DIR"
if [[ ! -t 0 ]]; then fail 'Run interactively in a terminal (initial pose confirmation is required).'; fi
read -r -p 'Confirm motor drive is physically disabled; type YES to start: ' confirm
[[ "$confirm" == YES ]] || fail 'Startup cancelled.'

# 1-3: Velodyne driver, mounting TF and cloud conversion.
start velodyne_driver ros2 launch velodyne_driver velodyne_driver_node-VLP16-launch.py
check_topic /velodyne_packets --qos-reliability best_effort --field header
start velodyne_tf ros2 run tf2_ros static_transform_publisher \
  --x 0 --y 0 --z 0.8 --roll 0 --pitch 0 --yaw 0 \
  --frame-id base_link --child-frame-id velodyne
start velodyne_cloud ros2 launch velodyne_pointcloud velodyne_transform_node-VLP16-launch.py
check_topic /velodyne_points --qos-reliability best_effort --field header
check_tf base_link velodyne

# 4-6: Optional camera and IMU (not inputs to this ICP command).
if (( RUN_CAMERA )); then
  start camera ros2 launch realsense2_camera rs_launch.py \
    rgb_camera.color_profile:=320x240x30 enable_sync:=true \
    align_depth.enable:=true enable_gyro:=true enable_accel:=true unite_imu_method:=2
  start camera_tf ros2 run tf2_ros static_transform_publisher \
    --x 0.15 --y 0.0 --z 0.30 --roll 0 --pitch 0 --yaw 0 \
    --frame-id base_link --child-frame-id camera_link
  start imu_filter ros2 run imu_filter_madgwick imu_filter_madgwick_node \
    --ros-args -p use_mag:=false -p world_frame:=enu -p publish_tf:=false \
    -r imu/data_raw:=/camera/camera/imu -r imu/data:=/imu/data
  check_topic /imu/data --qos-reliability best_effort --field header
fi

# 7: ICP tracks base_link, not velodyne. No mapping node or competing TF.
start icp_odometry ros2 run rtabmap_odom icp_odometry --ros-args \
  -r scan_cloud:=/velodyne_points -r scan:=/unused_icp_scan -r odom:=/icp_odom \
  -p frame_id:=base_link -p odom_frame_id:=odom -p publish_tf:=true -p qos:=2
check_topic /icp_odom --qos-reliability best_effort --field child_frame_id
grep -qx 'base_link' "$LOG_DIR/check__icp_odom.log" || grep -q 'base_link' "$LOG_DIR/check__icp_odom.log" || fail 'Unexpected ICP child frame.'
check_tf odom base_link

# 8: Preserve the screenshot's diagnostic scan bounds. NOT validated for driving.
start laserscan ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node \
  --ros-args -r cloud_in:=/velodyne_points -r scan:=/scan \
  -p min_height:=-2.0 -p max_height:=2.0 -p range_min:=0.2 -p range_max:=20.0
check_topic /scan --qos-reliability best_effort --field header

# 9-10: Saved map, AMCL and RViz.
start localization ros2 launch nav2_bringup localization_launch.py \
  "map:=$MAP_FILE" "params_file:=$PARAMS_FILE" use_sim_time:=false
check_active /map_server
check_active /amcl
check_topic /map --qos-reliability reliable --qos-durability transient_local --field info
if (( RUN_RVIZ )); then
  RVIZ_CONFIG="$(ros2 pkg prefix --share nav2_bringup)/rviz/nav2_default_view.rviz"
  if [[ -r "$RVIZ_CONFIG" ]]; then start rviz rviz2 -d "$RVIZ_CONFIG"; else start rviz rviz2; fi
else
  echo 'Open RViz2 on the base station using the same ROS domain.'
fi
cat <<'POSE'
In RViz2: Fixed Frame = map; Map topic = /map (Reliable, Transient Local).
Add LaserScan /scan (Best Effort) and set 2D Pose Estimate to the robot's
actual location and heading. Confirm that the scan aligns with the saved map.
POSE
read -r -p 'Press Enter AFTER setting the initial pose (motor drive disabled): ' _
check_tf map base_link

# 11: Navigation launch from the last screenshot.
start navigation ros2 launch nav2_bringup navigation_launch.py \
  "params_file:=$PARAMS_FILE" use_sim_time:=false
for node in /planner_server /controller_server /bt_navigator /velocity_smoother /collision_monitor; do
  check_active "$node"
done

# 12: Start the executable installed by the motor_interface package.
# Never start it by default or send an autonomous goal automatically.
if (( RUN_MOTOR )); then
  echo 'Motor interface requested for diagnostics only. Cancel all active goals.'
  read -r -p 'With physical motor drive STILL disabled, type YES to start the Arduino interface: ' confirm
  if [[ "$confirm" == YES ]]; then
    start motor_interface ros2 run motor_interface arduino_interface
    ros2 node info /motor_interface || true
    ros2 topic info /cmd_vel -v || true
  else
    echo 'Arduino interface not started.'
  fi
else
  echo 'Arduino interface NOT started. Use --with-motor-interface to opt in.'
fi
cat <<'DONE'
ROS startup checks passed. This does NOT certify autonomous movement is safe.
Known outstanding issue: ICP ~2 Hz, TF timestamp extrapolation, collision
monitor suppressing /cmd_vel. The broad scan filter and mounting transforms
also need physical validation. Do not drive until these issues are resolved.
No parameters were edited and no navigation goal was sent by this script.
DONE
echo "Logs: $LOG_DIR (or $HOME/navigation_logs/latest)"
echo 'Press Ctrl+C to stop this session (not an emergency stop).'
while true; do check_children; sleep 2; done
