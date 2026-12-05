#include <gtest/gtest.h>

#include <limits>

#include "wheel_mixer.hpp"

using motor_interface::WheelCalibration;
using motor_interface::mix_wheels;

// Speeds from nav2_params.yaml.
constexpr double slowest_drive = 0.14;
constexpr double pivot_rate = 0.30;

TEST(WheelMixer, StopsForZeroAndNegligibleCommands)
{
  for (const double tiny : {0.0, 0.01, -0.01}) {
    const auto wheels = mix_wheels(tiny, tiny, WheelCalibration{});
    EXPECT_EQ(wheels.left, 0);
    EXPECT_EQ(wheels.right, 0);
  }
}

TEST(WheelMixer, SlowestNavigationCommandsClearBreakaway)
{
  const WheelCalibration calibration;
  for (const double sign : {1.0, -1.0}) {
    const auto drive = mix_wheels(sign * slowest_drive, 0.0, calibration);
    EXPECT_GT(sign * drive.left, calibration.left_breakaway);
    EXPECT_GT(sign * drive.right, calibration.right_breakaway);
    const auto pivot = mix_wheels(0.0, sign * pivot_rate, calibration);
    EXPECT_LT(sign * pivot.left, -calibration.left_breakaway);
    EXPECT_GT(sign * pivot.right, calibration.right_breakaway);
  }
}

TEST(WheelMixer, ReverseMirrorsForwardAndSpeedIsMonotonic)
{
  const WheelCalibration calibration;
  int previous = 0;
  for (double speed = 0.05; speed < 0.6; speed += 0.05) {
    const auto forward = mix_wheels(speed, 0.0, calibration);
    const auto reverse = mix_wheels(-speed, 0.0, calibration);
    EXPECT_EQ(forward.left, -reverse.left);
    EXPECT_EQ(forward.right, -reverse.right);
    EXPECT_GT(forward.left, previous);
    previous = forward.left;
  }
}

TEST(WheelMixer, SaturationKeepsTheWheelRatio)
{
  const auto wheels = mix_wheels(3.5, 0.0, WheelCalibration{});
  EXPECT_EQ(wheels.left, 300);
  EXPECT_NEAR(wheels.right / 300.0, (244.8 * 3.5 + 80.0) / (288.0 * 3.5 + 94.0), 0.01);
}

TEST(WheelMixer, StopsWhenTheMixOverflows)
{
  const auto wheels = mix_wheels(std::numeric_limits<double>::max(), 0.0, WheelCalibration{});
  EXPECT_EQ(wheels.left, 0);
  EXPECT_EQ(wheels.right, 0);
}
