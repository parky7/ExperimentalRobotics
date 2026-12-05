#include "nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace fridgebot_controller
{
// Upstream pure pursuit, registered from this library for use as the rotation shim's primary controller.
// PoseTimedReversePath links the upstream library, so loading this one registers the upstream class with
// the controller server's plugin loader. The shim has its own loader, which then cannot create that class.
class ForwardPurePursuit : public
  nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController {};
}  // namespace fridgebot_controller

PLUGINLIB_EXPORT_CLASS(fridgebot_controller::ForwardPurePursuit, nav2_core::Controller)
