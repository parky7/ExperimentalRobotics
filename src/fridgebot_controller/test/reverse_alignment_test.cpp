#include <gtest/gtest.h>

#include <vector>

#include "reverse_alignment.hpp"

using fridgebot_controller::RearAlignment;
using fridgebot_controller::rearHeadingError;

struct Point
{
  struct {struct {double x, y;} position;} pose;
};

static std::vector<Point> line(double x0, double y0, double x1, double y1)
{
  std::vector<Point> path;
  for (int i = 0; i <= 40; ++i) {
    const double t = i / 40.0;
    path.push_back({{{x0 + t * (x1 - x0), y0 + t * (y1 - y0)}}});
  }
  return path;
}

TEST(RearHeading, IsZeroWhenThePathIsStraightBehind)
{
  // Drove +X to the turnaround point. Home is behind.
  EXPECT_NEAR(rearHeadingError(line(2, 0, 0, 0), 2, 0, 0.0, 0.6), 0.0, 1e-9);
  // Same leg with the map rotated.
  EXPECT_NEAR(rearHeadingError(line(0, 2, 0, 0), 0, 2, M_PI_2, 0.6), 0.0, 1e-9);
}

TEST(RearHeading, TurnsTheRearTowardTheNextLeg)
{
  // Facing +X with the rear toward -X. A path toward +Y needs a clockwise quarter turn.
  EXPECT_NEAR(rearHeadingError(line(0, 0, 0, 2), 0, 0, 0.0, 0.6), -M_PI_2, 1e-9);
  EXPECT_NEAR(rearHeadingError(line(0, 0, 0, -2), 0, 0, 0.0, 0.6), M_PI_2, 1e-9);
}

TEST(RearHeading, IgnoresPassedPointsAndUsesTheGoalWhenClose)
{
  EXPECT_NEAR(rearHeadingError(line(2, 0, 0, 0), 1, 0, 0.0, 0.6), 0.0, 1e-9);
  EXPECT_NEAR(rearHeadingError(line(2, 0, 0, 0), 0.3, 0, 0.0, 0.6), 0.0, 1e-9);
}

TEST(RearAlignmentState, BacksUpWithoutTurningAtTheTurnaround)
{
  RearAlignment alignment;
  EXPECT_EQ(alignment.update(0.0, 0.785), 0);
  EXPECT_EQ(alignment.update(0.7, 0.785), 0);
  EXPECT_EQ(alignment.update(-0.7, 0.785), 0);
}

TEST(RearAlignmentState, HoldsTheTurnUntilAlignedAndAcrossTheWrap)
{
  RearAlignment alignment;
  EXPECT_EQ(alignment.update(3.1, 0.785), 1);
  EXPECT_EQ(alignment.update(-3.1, 0.785), 1);
  EXPECT_EQ(alignment.update(0.5, 0.785), 1);
  EXPECT_EQ(alignment.update(0.2, 0.785), 0);
  EXPECT_EQ(alignment.update(0.5, 0.785), 0);
  EXPECT_EQ(alignment.update(-1.0, 0.785), -1);
  alignment.reset();
  EXPECT_EQ(alignment.update(-0.5, 0.785), 0);
}
