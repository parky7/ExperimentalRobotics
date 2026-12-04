#include <utility>

#include "path_heading.hpp"
#include "nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace fridgebot_controller
{
class PoseTimedReversePath : public
  nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    const auto node = parent.lock();
    clock_ = node->get_clock();
    RegulatedPurePursuitController::configure(
      parent, std::move(name), std::move(tf), std::move(costmap_ros));
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override
  {
    requireFreshPose(pose.header.stamp, clock_->now(), 0.50);
    auto cmd = RegulatedPurePursuitController::computeVelocityCommands(pose, velocity, goal_checker);
    if (cmd.twist.linear.x > 0.0 || (cmd.twist.linear.x == 0.0 && cmd.twist.angular.z != 0.0)) {
      throw nav2_core::NoValidControl("Reverse return requires a path behind the chassis");
    }
    return cmd;
  }

private:
  rclcpp::Clock::SharedPtr clock_;
};
}  // namespace fridgebot_controller

PLUGINLIB_EXPORT_CLASS(fridgebot_controller::PoseTimedReversePath, nav2_core::Controller)
