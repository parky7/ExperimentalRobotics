#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace perception
{
// The face of the box the robot docks to, and how closely a brown region must match it.
struct BoxModel
{
  double width = 0.415;     // m, across the face.
  double height = 0.33;     // m, floor to top.
  double tolerance = 0.25;  // Largest relative error in either dimension.
  double min_fill = 0.6;    // Smallest share of its bounding rectangle a region fills. A box face is solid.
};

// A brown region in the image, sized at its depth.
struct Region
{
  double width = 0.0;        // m
  double height = 0.0;       // m
  double fill = 0.0;         // Area inside the outline over the area of the bounding rectangle.
  bool width_cut = false;    // Touches the left or right edge of the image, so the box may extend past it.
  bool height_cut = false;   // Touches the top or bottom edge.
};

// Scales a bounding rectangle (pixels) to metres at depth z (m), for focal lengths fx and fy (pixels).
inline Region size_region(
  int x, int y, int width, int height, double area, double z, double fx, double fy, int cols, int rows)
{
  Region region;
  region.width = width * z / fx;
  region.height = height * z / fy;
  region.fill = width > 0 && height > 0 ? area / (static_cast<double>(width) * height) : 0.0;
  region.width_cut = x <= 1 || x + width >= cols - 1;
  region.height_cut = y <= 1 || y + height >= rows - 1;
  return region;
}

// How far a region is from the box: the larger relative error of its two sides, so 0 is exact. Negative when it
// cannot be the box. The whole width must be in view, because docking aims at the centre of the face. Close up,
// the camera cannot see the bottom of the face, so a height cut by the image edge only has to be plausible.
inline double box_mismatch(const Region & region, const BoxModel & box)
{
  if (region.width_cut || !(region.width > 0.0) || !(region.height > 0.0) || region.fill < box.min_fill) {
    return -1.0;
  }
  const double width_error = std::abs(region.width / box.width - 1.0);
  if (width_error > box.tolerance) {return -1.0;}
  if (region.height_cut) {
    const bool plausible = region.height >= 0.4 * box.height && region.height <= box.height * (1.0 + box.tolerance);
    return plausible ? width_error : -1.0;
  }
  const double height_error = std::abs(region.height / box.height - 1.0);
  return height_error <= box.tolerance ? std::max(width_error, height_error) : -1.0;
}

// Median of depth readings in millimetres, in metres. Zero readings (no depth) must be left out by the caller.
// NaN with fewer than min_count readings.
inline double median_depth(std::vector<uint16_t> & millimetres, std::size_t min_count)
{
  if (millimetres.empty() || millimetres.size() < min_count) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  const auto middle = millimetres.begin() + static_cast<std::ptrdiff_t>(millimetres.size() / 2);
  std::nth_element(millimetres.begin(), middle, millimetres.end());
  return *middle / 1000.0;
}
}  // namespace perception
