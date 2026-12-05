#include <mutex>
#include <optional>
#include <string>
#include <utility>

#include "path_heading.hpp"
#include "reverse_alignment.hpp"
#include "nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace fridgebot_controller
{
// Back up along the path. At a sharp corner, turn in place until the rear faces the next stretch.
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

  void setPlan(const nav_msgs::msg::Path & path) override
  {
    plan_ = path;
    RegulatedPurePursuitController::setPlan(path);
  }

  void reset() override
  {
    alignment_.reset();
    RegulatedPurePursuitController::reset();
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override
  {
    requireFreshPose(pose.header.stamp, clock_->now(), 0.50);
    if (const auto turn = alignRear(pose)) {
      return *turn;
    }
    auto cmd = RegulatedPurePursuitController::computeVelocityCommands(pose, velocity, goal_checker);
    if (cmd.twist.linear.x > 0.0 || (cmd.twist.linear.x == 0.0 && cmd.twist.angular.z != 0.0)) {
      throw nav2_core::NoValidControl("Reverse return requires a path behind the chassis");
    }
    return cmd;
  }

private:
  std::optional<geometry_msgs::msg::TwistStamped> alignRear(
    const geometry_msgs::msg::PoseStamped & pose)
  {
    if (plan_.poses.empty()) {
      return std::nullopt;  // The base controller reports the invalid path.
    }
    std::lock_guard<std::mutex> params_lock(param_handler_->getMutex());
    geometry_msgs::msg::PoseStamped robot;
    try {
      robot = tf_->transform(
        pose, plan_.header.frame_id, tf2::durationFromSec(params_->transform_tolerance));
    } catch (const tf2::TransformException & error) {
      throw nav2_core::NoValidControl(std::string("Reverse return: ") + error.what());
    }
    const auto & q = robot.pose.orientation;
    const double yaw = std::atan2(
      2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    const double error = rearHeadingError(
      plan_.poses, robot.pose.position.x, robot.pose.position.y, yaw, params_->lookahead_dist);
    const int direction = alignment_.update(error, params_->rotate_to_heading_min_angle);
    if (direction == 0) {
      return std::nullopt;
    }

    geometry_msgs::msg::TwistStamped cmd;
    cmd.header = pose.header;
    // The velocity smoother limits the acceleration.
    cmd.twist.angular.z = direction * params_->rotate_to_heading_angular_vel;
    auto * costmap = costmap_ros_->getCostmap();
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> grid_lock(*costmap->getMutex());
    if (params_->use_collision_detection && collision_checker_->isCollisionImminent(
        pose, 0.0, cmd.twist.angular.z, params_->lookahead_dist))
    {
      throw nav2_core::NoValidControl("Reverse return: turning in place would hit an obstacle");
    }
    return cmd;
  }

  rclcpp::Clock::SharedPtr clock_;
  nav_msgs::msg::Path plan_;
  RearAlignment alignment_;
};
}  // namespace fridgebot_controller

PLUGINLIB_EXPORT_CLASS(fridgebot_controller::PoseTimedReversePath, nav2_core::Controller)
