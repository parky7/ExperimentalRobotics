#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "wheel_mixer.hpp"
#include "yaw_rate_loop.hpp"

using motor_interface::WheelCalibration;
using motor_interface::YawRateLoop;
using motor_interface::mix_wheels;

// Speeds from nav2_params.yaml.
constexpr double slowest_drive = 0.12;
constexpr double fastest_drive = 0.17;
constexpr double turn_rate = 0.32;

TEST(WheelMixer, StopsForZeroAndNegligibleCommands)
{
  for (const double tiny : {0.0, 0.01, -0.01}) {
    const auto wheels = mix_wheels(tiny, tiny, 0.0, WheelCalibration{});
    EXPECT_EQ(wheels.left, 0);
    EXPECT_EQ(wheels.right, 0);
  }
}

TEST(WheelMixer, TurningInPlaceDrivesBothSidesInOppositeDirections)
{
  const WheelCalibration calibration;
  for (const double sign : {1.0, -1.0}) {
    const auto pivot = mix_wheels(0.0, sign * turn_rate, 0.0, calibration);
    EXPECT_LT(sign * pivot.left, -calibration.left_breakaway);
    EXPECT_GT(sign * pivot.right, calibration.right_breakaway);
  }
}

TEST(WheelMixer, BothSidesKeepDrivingThroughEveryArc)
{
  const WheelCalibration calibration;
  for (const double speed : {slowest_drive, fastest_drive}) {
    for (const double sign : {1.0, -1.0}) {
      for (double angular = -turn_rate; angular <= turn_rate; angular += 0.05) {
        for (const double trim : {-YawRateLoop::max_trim, 0.0, YawRateLoop::max_trim}) {
          const auto wheels = mix_wheels(sign * speed, angular, trim, calibration);
          EXPECT_GT(sign * wheels.left, calibration.left_breakaway - 1.0);
          EXPECT_GT(sign * wheels.right, calibration.right_breakaway - 1.0);
          EXPECT_LT(sign * wheels.left, motor_interface::max_wheel_command + 1.0);
          EXPECT_LT(sign * wheels.right, motor_interface::max_wheel_command + 1.0);
        }
      }
    }
  }
}

TEST(WheelMixer, CounterclockwiseRequestsFavorTheRightSideInBothDirections)
{
  const WheelCalibration calibration;
  for (const double speed : {fastest_drive, -fastest_drive}) {
    const auto straight = mix_wheels(speed, 0.0, 0.0, calibration);
    const auto turning = mix_wheels(speed, turn_rate, 0.0, calibration);
    const auto trimmed = mix_wheels(speed, 0.0, 40.0, calibration);
    EXPECT_GT(turning.right - turning.left, straight.right - straight.left + 90);
    EXPECT_GT(trimmed.right - trimmed.left, straight.right - straight.left + 70);
  }
}

TEST(WheelMixer, ReverseMirrorsForwardAndSpeedIsMonotonic)
{
  const WheelCalibration calibration;
  int previous = 0;
  for (double speed = 0.05; speed < 0.6; speed += 0.05) {
    const auto forward = mix_wheels(speed, 0.0, 0.0, calibration);
    const auto reverse = mix_wheels(-speed, 0.0, 0.0, calibration);
    EXPECT_EQ(forward.left, -reverse.left);
    EXPECT_EQ(forward.right, -reverse.right);
    EXPECT_GT(forward.left, previous);
    previous = forward.left;
  }
}

TEST(WheelMixer, SaturationKeepsTheWheelRatio)
{
  const auto wheels = mix_wheels(3.5, 0.0, 0.0, WheelCalibration{});
  EXPECT_EQ(wheels.left, 300);
  EXPECT_NEAR(wheels.right / 300.0, (200.0 * 3.5 + 80.0) / (235.0 * 3.5 + 94.0), 0.01);
}

TEST(WheelMixer, StopsWhenTheMixOverflows)
{
  const auto wheels = mix_wheels(std::numeric_limits<double>::max(), 0.0, 0.0, WheelCalibration{});
  EXPECT_EQ(wheels.left, 0);
  EXPECT_EQ(wheels.right, 0);
}

TEST(YawRate, IsIndependentOfTheImuMounting)
{
  // Counterclockwise at 0.5 rad/s, with z up and in a camera optical frame, where y points down.
  EXPECT_NEAR(motor_interface::yaw_rate_about_gravity(0.0, 0.0, 0.5, 0.0, 0.0, 9.81), 0.5, 1e-9);
  EXPECT_NEAR(motor_interface::yaw_rate_about_gravity(0.0, -0.5, 0.0, 0.0, -9.81, 0.0), 0.5, 1e-9);
  EXPECT_TRUE(std::isnan(motor_interface::yaw_rate_about_gravity(0.0, 0.0, 0.5, 0.0, 0.0, 0.0)));
}

TEST(YawRateLoop, PushesHarderWhileStalledAndBacksOffWhenTooFast)
{
  for (const double sign : {1.0, -1.0}) {
    YawRateLoop loop;
    double trim = 0.0;
    for (int i = 0; i < 20; ++i) trim = loop.update(sign * turn_rate, 0.0, 0.05);
    EXPECT_GT(sign * trim, 60.0);
    for (int i = 0; i < 200; ++i) trim = loop.update(sign * turn_rate, 0.0, 0.05);
    EXPECT_NEAR(sign * trim, YawRateLoop::max_trim, 1e-9);
    for (int i = 0; i < 40; ++i) trim = loop.update(sign * turn_rate, sign * 1.0, 0.05);
    EXPECT_LT(sign * trim, 0.0);
    EXPECT_FALSE(loop.faulted());
  }
}

TEST(YawRateLoop, TurnsItselfOffWhenTheGyroSignIsWrong)
{
  YawRateLoop loop;
  double trim = 0.0;
  for (int i = 0; i < 10; ++i) trim = loop.update(turn_rate, -0.5, 0.05);
  EXPECT_TRUE(loop.faulted());
  EXPECT_EQ(trim, 0.0);
  EXPECT_EQ(loop.update(turn_rate, 0.0, 0.05), 0.0);
}
