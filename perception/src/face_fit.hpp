#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numeric>
#include <vector>

namespace perception
{
struct FacePoint
{
  double x;  // Forward, m.
  double y;  // Left, m.
};

struct FaceFit
{
  bool valid = false;
  double yaw = 0.0;           // Heading that points straight into the face, rad.
  double yaw_variance = 0.0;  // rad²
  std::size_t inliers = 0;
};

// Fits the vertical face of the box as a line x = a + b * y through depth points, in a frame with x forward and
// y left (base_link). The face crosses the robot's view, so y spans the face and x barely changes.
//
// Candidate lines through pairs of points from opposite sides of the face are scored by how many points lie
// within max_residual. The best one picks the inliers for a least-squares fit, so a frame post or wall caught at
// one edge of the box cannot tilt the result.
inline FaceFit fitFace(
  const std::vector<FacePoint> & points, double max_residual = 0.03, std::size_t min_points = 30,
  double min_width = 0.10)
{
  FaceFit fit;
  min_points = std::max<std::size_t>(min_points, 3);
  if (points.size() < min_points) {return fit;}

  std::vector<std::size_t> order(points.size());
  std::iota(order.begin(), order.end(), 0);
  std::sort(order.begin(), order.end(), [&](std::size_t i, std::size_t j) {return points[i].y < points[j].y;});
  const auto count_inliers = [&](double a, double b) {
      std::size_t count = 0;
      for (const auto & point : points) {
        count += std::abs(point.x - (a + b * point.y)) <= max_residual;
      }
      return count;
    };
  const std::size_t third = order.size() / 3;
  const std::size_t step = std::max<std::size_t>(1, third / 15);
  std::size_t best = 0;
  double a = 0.0, b = 0.0;
  for (std::size_t i = 0; i < third; i += step) {
    for (std::size_t j = order.size() - third; j < order.size(); j += step) {
      const auto & p = points[order[i]];
      const auto & q = points[order[j]];
      if (q.y - p.y < min_width / 2.0) {continue;}
      const double slope = (q.x - p.x) / (q.y - p.y);
      const double offset = p.x - slope * p.y;
      const std::size_t count = count_inliers(offset, slope);
      if (count > best) {
        best = count;
        a = offset;
        b = slope;
      }
    }
  }
  if (best < min_points) {return fit;}

  for (int pass = 0; pass < 2; ++pass) {
    double n = 0.0, sum_y = 0.0, sum_x = 0.0, low = INFINITY, high = -INFINITY;
    for (const auto & point : points) {
      if (std::abs(point.x - (a + b * point.y)) > max_residual) {continue;}
      n += 1.0;
      sum_y += point.y;
      sum_x += point.x;
      low = std::min(low, point.y);
      high = std::max(high, point.y);
    }
    if (n < static_cast<double>(min_points) || high - low < min_width) {return fit;}
    const double mean_y = sum_y / n;
    const double mean_x = sum_x / n;
    double syy = 0.0, sxy = 0.0;
    for (const auto & point : points) {
      if (std::abs(point.x - (a + b * point.y)) > max_residual) {continue;}
      syy += (point.y - mean_y) * (point.y - mean_y);
      sxy += (point.y - mean_y) * (point.x - mean_x);
    }
    const double new_b = sxy / syy;
    const double new_a = mean_x - new_b * mean_y;
    if (pass == 1) {
      double sum_squares = 0.0;
      for (const auto & point : points) {
        const double residual = point.x - (new_a + new_b * point.y);
        if (std::abs(point.x - (a + b * point.y)) <= max_residual) {sum_squares += residual * residual;}
      }
      // Slope variance from the scatter about the line, carried through yaw = -atan(b).
      const double slope_variance = sum_squares / (n - 2.0) / syy;
      fit.inliers = static_cast<std::size_t>(n);
      fit.yaw = -std::atan(new_b);
      fit.yaw_variance = slope_variance / ((1.0 + new_b * new_b) * (1.0 + new_b * new_b));
      fit.valid = std::isfinite(fit.yaw) && std::isfinite(fit.yaw_variance);
    }
    a = new_a;
    b = new_b;
  }
  return fit;
}
}  // namespace perception
