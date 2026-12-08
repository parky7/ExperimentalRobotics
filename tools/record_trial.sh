#!/usr/bin/env bash
# Records one trial for offline tuning. Run it on the robot in a second terminal with the same ROS environment
# (the sourced overlay and ROS_DOMAIN_ID) once the launch is up, and before the trial starts. Ctrl+C stops it.
#
#   tools/record_trial.sh sensors front-check    Drive power off: sensors, TF and the box detector.
#   tools/record_trial.sh route   straight-3m    Waypoint runs.
#   tools/record_trial.sh dock    box-1m         Docking. Adds the camera images, about 10 MB/s.
#
# Each trial goes to ~/fridgebot_trials/<time>-<label>/ (or $TRIAL_DIR) with the bag, the active parameters of the
# main nodes and the git version. Send the whole folder.
set -euo pipefail

kind=${1:-}
label=${2:-$kind}
case "$kind" in
  sensors|route|dock) ;;
  *) sed -n '2,10p' "$0"; exit 2 ;;
esac

repo=$(cd "$(dirname "$0")/.." && pwd)
out="${TRIAL_DIR:-$HOME/fridgebot_trials}/$(date +%Y%m%d-%H%M%S)-${label// /_}"
mkdir -p "$out/params"
{ git -C "$repo" rev-parse HEAD; git -C "$repo" status --short; } > "$out/git.txt" 2>&1 || true

# Parameters as they are running, not as the files say. Runs alongside the recording.
(
  for node in motor_interface controller_server velocity_smoother collision_monitor bt_navigator \
              waypoint_return box_docker image_converter; do
    timeout 15 ros2 param dump "/$node" > "$out/params/$node.yaml" 2>/dev/null || rm -f "$out/params/$node.yaml"
  done
) &

topics=(
  /tf /tf_static /rosout
  /icp_odom /rtabmap/odom_info /imu/data /camera/camera/imu
  /cmd_vel_nav /cmd_vel_smoothed /waypoint_navigation/cmd_vel /collision_monitor_state
  /scan /velodyne_packets
)
if [[ $kind == route || $kind == dock ]]; then
  topics+=(
    /plan /received_global_plan /lookahead_point
    /navigate_to_pose/_action/status /navigate_to_pose/_action/feedback
    /waypoint_return/markers /waypoint_return/trace /clicked_point /turnaround_point
    /map /local_costmap/costmap /local_costmap/published_footprint
  )
fi
if [[ $kind == sensors || $kind == dock ]]; then
  topics+=(
    /object_pose /object_position /object_box
    /box_docker/dock/_action/status /box_docker/undock/_action/status
    /camera/camera/color/image_raw /camera/camera/color/camera_info
    /camera/camera/aligned_depth_to_color/image_raw
  )
fi

echo "Recording ${#topics[@]} topics to $out/bag. Press Ctrl+C to stop."
ros2 bag record --storage mcap --storage-preset-profile zstd_fast -o "$out/bag" "${topics[@]}"
