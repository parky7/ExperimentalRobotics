#pragma once

#include <algorithm>
#include <cmath>
#include <iterator>

namespace fridgebot_controller
{
// Angle to turn, counterclockwise positive, for the rear of the chassis to face the path.
// The robot position and yaw are in the frame of the path.
template<typename Poses>
double rearHeadingError(const Poses & path, double x, double y, double yaw, double lookahead)
{
  const auto distance = [x, y](const auto & point) {
      return std::hypot(point.pose.position.x - x, point.pose.position.y - y);
    };
  const auto nearest = std::min_element(
    path.begin(), path.end(),
    [&](const auto & a, const auto & b) {return distance(a) < distance(b);});
  auto target = std::find_if(
    nearest, path.end(), [&](const auto & point) {return distance(point) >= lookahead;});
  if (target == path.end()) {
    target = std::prev(path.end());
  }
  const double bearing = std::atan2(target->pose.position.y - y, target->pose.position.x - x);
  return std::remainder(bearing + M_PI - yaw, 2.0 * M_PI);
}

// Decides when a reverse leg needs a turn in place, with hysteresis.
class RearAlignment
{
public:
  // Returns the turn direction (+1 counterclockwise, -1 clockwise), or 0 to back up.
  int update(double error, double engage_angle)
  {
    if (std::abs(error) <= (direction_ == 0 ? engage_angle : disengage_angle)) {
      direction_ = 0;
    } else if (direction_ == 0 || std::abs(error) < keep_direction_angle) {
      direction_ = error > 0.0 ? 1 : -1;
    }
    return direction_;
  }

  void reset() {direction_ = 0;}

private:
  static constexpr double disengage_angle = 0.25;
  // The sign of the error flips with noise near 180 degrees. Finish the turn under way.
  static constexpr double keep_direction_angle = 2.5;
  int direction_ = 0;
};
}  // namespace fridgebot_controller
