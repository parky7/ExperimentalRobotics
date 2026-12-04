#pragma once

#include <cmath>
#include <string>
#include "nav2_core/controller_exceptions.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.hpp"

namespace fridgebot_controller
{
inline void requireFreshPose(
  const builtin_interfaces::msg::Time & pose_stamp, const rclcpp::Time & now, double max_age)
{
  const rclcpp::Time stamp(pose_stamp, now.get_clock_type());
  const double age = (now - stamp).seconds();
  if (stamp.nanoseconds() == 0 || age < 0.0) {
    throw nav2_core::NoValidControl("Rotation Shim: invalid base pose timestamp");
  }
  if (age > max_age) {
    throw nav2_core::NoValidControl(
      "Rotation Shim: base pose age " + std::to_string(age) +
      " s exceeds control limit " + std::to_string(max_age) + " s");
  }
}

inline double pathHeading(
  tf2_ros::Buffer & tf, geometry_msgs::msg::PoseStamped sample,
  const builtin_interfaces::msg::Time & pose_stamp, const std::string & base_frame)
{
  // The waypoint is fixed in the plan frame. Evaluate it at the same instant
  // as the robot pose used by the footprint collision simulation.
  sample.header.stamp = pose_stamp;
  try {
    const auto point = tf.transform(sample, base_frame).pose.position;
    return std::atan2(point.y, point.x);
  } catch (const tf2::TransformException & error) {
    throw nav2_core::NoValidControl(std::string("Rotation Shim: ") + error.what());
  }
}
}  // namespace fridgebot_controller
