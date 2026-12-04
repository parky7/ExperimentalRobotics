#include <gtest/gtest.h>
#include "path_heading.hpp"

TEST(PathHeading, UsesMeasuredPoseForLeftRightAndStraight)
{
  auto clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
  tf2_ros::Buffer tf(clock);
  const rclcpp::Time measured(10, 0, RCL_ROS_TIME);
  const rclcpp::Time now(10, 210000000, RCL_ROS_TIME);
  geometry_msgs::msg::TransformStamped tr;
  tr.header.stamp = measured;
  tr.header.frame_id = "map";
  tr.child_frame_id = "odom";
  tr.transform.rotation.w = 1.0;
  ASSERT_TRUE(tf.setTransform(tr, "map", true));
  tr.header.frame_id = "odom";
  tr.child_frame_id = "base_link";
  tr.transform.translation.x = 1.0;
  // Body faces map +Y. Its left is map -X.
  tr.transform.rotation.z = std::sqrt(0.5);
  tr.transform.rotation.w = std::sqrt(0.5);
  ASSERT_TRUE(tf.setTransform(tr, "icp"));
  geometry_msgs::msg::PoseStamped point;
  point.header.frame_id = "map";
  point.header.stamp = now;
  point.pose.orientation.w = 1.0;
  ASSERT_THROW(tf.transform(point, "base_link"), tf2::ExtrapolationException);
  EXPECT_NO_THROW(fridgebot_controller::requireFreshPose(measured, now, 0.3));
  auto heading = [&]() {
    return fridgebot_controller::pathHeading(tf, point, measured, "base_link");
  };
  point.pose.position.y = 1.0;
  point.pose.position.x = 0.0;
  EXPECT_NEAR(heading(), std::atan(1.0), 1e-8);
  point.pose.position.x = 2.0;
  EXPECT_NEAR(heading(), -std::atan(1.0), 1e-8);
  point.pose.position.x = 1.0;
  EXPECT_NEAR(heading(), 0.0, 1e-8);
}

TEST(PathHeading, RejectsMissingStaleZeroAndFutureTransforms)
{
  auto clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
  tf2_ros::Buffer tf(clock);
  geometry_msgs::msg::PoseStamped point;
  point.header.frame_id = "map";
  const rclcpp::Time now(10, 0, RCL_ROS_TIME);
  EXPECT_THROW(fridgebot_controller::pathHeading(tf, point, now, "base_link"),
    nav2_core::NoValidControl);
  for (int seconds : {0, 9, 11}) {
    EXPECT_THROW(fridgebot_controller::requireFreshPose(
      rclcpp::Time(seconds, 0, RCL_ROS_TIME), now, 0.3),
      nav2_core::NoValidControl);
  }
}

TEST(PathHeading, ResumesAfterDelayedIcpUpdateDuringAlignment)
{
  auto clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
  tf2_ros::Buffer tf(clock);
  geometry_msgs::msg::TransformStamped tr;
  tr.header.frame_id = "map";
  tr.child_frame_id = "base_link";
  tr.header.stamp = rclcpp::Time(10, 0, RCL_ROS_TIME);
  tr.transform.rotation.w = 1.0;
  ASSERT_TRUE(tf.setTransform(tr, "icp"));
  geometry_msgs::msg::PoseStamped point;
  point.header.frame_id = "map";
  point.pose.position.x = 1.0;
  point.pose.position.y = 1.0;
  point.pose.orientation.w = 1.0;

  auto headingAt = [&](const rclcpp::Time & now) {
    fridgebot_controller::requireFreshPose(tr.header.stamp, now, 0.50);
    return fridgebot_controller::pathHeading(tf, point, tr.header.stamp, "base_link");
  };
  EXPECT_NEAR(headingAt(rclcpp::Time(10, 389000000, RCL_ROS_TIME)), std::atan(1.0), 1e-8);
  EXPECT_THROW(headingAt(rclcpp::Time(10, 539000000, RCL_ROS_TIME)), nav2_core::NoValidControl);
  tr.header.stamp = rclcpp::Time(10, 300000000, RCL_ROS_TIME);
  ASSERT_TRUE(tf.setTransform(tr, "icp"));
  EXPECT_NEAR(headingAt(rclcpp::Time(10, 586000000, RCL_ROS_TIME)), std::atan(1.0), 1e-8);
}
