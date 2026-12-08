#include <cmath>
#include <cstdint>
#include <vector>

#include <gtest/gtest.h>

#include "box_match.hpp"

using perception::BoxModel;
using perception::Region;
using perception::box_mismatch;
using perception::size_region;

namespace
{
// The 320x240 colour stream: about 233 px focal length.
constexpr double f = 233.0;
constexpr int cols = 320;
constexpr int rows = 240;

// A solid region centred in the image, for a face of the given size at distance z.
Region seen(double width, double height, double z, double fill = 0.95)
{
  const int w = static_cast<int>(std::lround(width * f / z));
  const int h = static_cast<int>(std::lround(height * f / z));
  return size_region((cols - w) / 2, (rows - h) / 2, w, h, fill * w * h, z, f, f, cols, rows);
}
}  // namespace

TEST(BoxMatch, AcceptsTheBoxAtDockingRanges)
{
  const BoxModel box;
  for (double z : {0.75, 1.0, 1.5, 2.5}) {
    const double mismatch = box_mismatch(seen(0.415, 0.33, z), box);
    EXPECT_GE(mismatch, 0.0) << z;
    EXPECT_LT(mismatch, 0.05) << z;
  }
}

TEST(BoxMatch, RejectsRegionsOfTheWrongSize)
{
  const BoxModel box;
  EXPECT_LT(box_mismatch(seen(0.20, 0.33, 1.0), box), 0.0);   // Too narrow.
  EXPECT_LT(box_mismatch(seen(0.80, 0.33, 1.0), box), 0.0);   // A wall or a shelf.
  EXPECT_LT(box_mismatch(seen(0.415, 0.10, 1.0), box), 0.0);  // A strip of floor or a shadow.
  EXPECT_LT(box_mismatch(seen(0.415, 0.33, 1.0, 0.4), box), 0.0);  // Ragged, not a solid face.
}

TEST(BoxMatch, PrefersTheCloserMatch)
{
  const BoxModel box;
  const double exact = box_mismatch(seen(0.415, 0.33, 1.2), box);
  const double rough = box_mismatch(seen(0.48, 0.30, 1.2), box);
  ASSERT_GE(rough, 0.0);
  EXPECT_LT(exact, rough);
}

TEST(BoxMatch, CloseUpTheBottomMayBeOutOfView)
{
  const BoxModel box;
  // 0.45 m from the camera, which is 0.30 m up: only the top 0.20 m of the face shows, down to the image edge.
  const int w = static_cast<int>(std::lround(0.415 * f / 0.45));
  const int h = static_cast<int>(std::lround(0.20 * f / 0.45));
  const Region close = size_region((cols - w) / 2, rows - h, w, h, 0.95 * w * h, 0.45, f, f, cols, rows);
  ASSERT_TRUE(close.height_cut);
  EXPECT_GE(box_mismatch(close, box), 0.0);
  // But the width must be in full, because docking aims at the centre.
  const Region cut_side = size_region(0, 60, w, 100, 0.95 * w * 100, 0.45, f, f, cols, rows);
  EXPECT_LT(box_mismatch(cut_side, box), 0.0);
}

TEST(BoxMatch, MedianDepthIgnoresStrayReadings)
{
  std::vector<uint16_t> samples(40, 1200);
  samples[0] = 300;    // Something in front of the box.
  samples[1] = 6000;   // Background through a gap.
  EXPECT_DOUBLE_EQ(perception::median_depth(samples, 20), 1.2);
  std::vector<uint16_t> few(5, 1200);
  EXPECT_TRUE(std::isnan(perception::median_depth(few, 20)));
}
