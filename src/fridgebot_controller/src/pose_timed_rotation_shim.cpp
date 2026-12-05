#include <stdexcept>
#include <utility>

#include "path_heading.hpp"
#include "nav2_rotation_shim_controller/nav2_rotation_shim_controller.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "pluginlib/exceptions.hpp"

namespace fridgebot_controller
{
class PoseTimedRotationShim : public nav2_rotation_shim_controller::RotationShimController
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    const auto node = parent.lock();
    const auto param_name = name + ".max_alignment_pose_age";
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    descriptor.description = "Maximum age of measured base pose during control, in seconds";
    nav2_util::declare_parameter_if_not_declared(
      node, param_name, rclcpp::ParameterValue(costmap_ros->getTransformTolerance()), descriptor);
    max_alignment_pose_age_ = node->get_parameter(param_name).as_double();
    if (!std::isfinite(max_alignment_pose_age_) || max_alignment_pose_age_ <= 0.0) {
      throw std::invalid_argument(param_name + " must be finite and positive");
    }
    RotationShimController::configure(parent, std::move(name), std::move(tf), std::move(costmap_ros));
    // Upstream only logs this failure, then crashes when the controller is activated.
    if (!primary_controller_) {
      throw pluginlib::CreateClassException("The rotation shim could not load its primary controller");
    }
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override
  {
    try {
      requireFreshPose(pose.header.stamp, clock_->now(), max_alignment_pose_age_);
    } catch (const nav2_core::NoValidControl &) {
      std::lock_guard<std::mutex> lock(mutex_);
      last_angular_vel_ = 0.0;
      throw;
    }
    // The live NavFn plan supplies positions. Keep upstream behavior for
    // callers opting into orientation-based or final-heading alignment.
    bool use_upstream_alignment;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      use_upstream_alignment = rotate_to_goal_heading_ || use_path_orientations_;
    }
    if (use_upstream_alignment) {
      return RotationShimController::computeVelocityCommands(pose, velocity, goal_checker);
    }
    if (path_updated_) {
      auto * costmap = costmap_ros_->getCostmap();
      std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> grid_lock(*costmap->getMutex());
      std::lock_guard<std::mutex> lock(mutex_);
      if (current_path_.poses.size() >= 2) {
        try {
          const double heading = pathHeading(
            *tf_, getSampledPathPt(), pose.header.stamp, costmap_ros_->getBaseFrameID());
          const double threshold =
            in_rotation_ ? angular_disengage_threshold_ : angular_dist_threshold_;
          if (std::abs(heading) > threshold) {
            auto cmd = computeRotateToHeadingCommand(heading, pose, velocity);
            if (!in_rotation_) {
              RCLCPP_DEBUG(logger_, "Starting pose-timed path alignment");
            }
            in_rotation_ = true;
            last_angular_vel_ = cmd.twist.angular.z;
            return cmd;
          }
        } catch (const nav2_core::NoValidControl &) {
          last_angular_vel_ = 0.0;
          throw;  // Controller server stops and retries within its failure tolerance.
        }
      }
      if (in_rotation_) {
        RCLCPP_DEBUG(logger_, "Path aligned, handing control to primary controller");
      }
      in_rotation_ = false;
      path_updated_ = false;
    }
    auto cmd = primary_controller_->computeVelocityCommands(pose, velocity, goal_checker);
    last_angular_vel_ = cmd.twist.angular.z;
    return cmd;
  }

private:
  double max_alignment_pose_age_ = 0.0;
};
}  // namespace fridgebot_controller

PLUGINLIB_EXPORT_CLASS(fridgebot_controller::PoseTimedRotationShim, nav2_core::Controller)
