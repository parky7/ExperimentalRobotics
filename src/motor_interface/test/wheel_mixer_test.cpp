#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "wheel_mixer.hpp"
#include "yaw_rate_loop.hpp"

using motor_interface::Mix;
using motor_interface::WheelCalibration;
using motor_interface::YawRateLoop;
using motor_interface::max_wheel_command;
using motor_interface::mix_wheels;
using motor_interface::side_effort;

namespace
{
// Speeds from nav2_params.yaml.
constexpr double cruise = 0.12;
constexpr double approach_floor = 0.10;
constexpr double turn_rate = 0.25;
constexpr double max_turn_trim = 120.0;

double straight_budget(double speed, const WheelCalibration & c)
{
  return side_effort(speed, c.left_breakaway, c.left_counts_per_mps, c.breakaway_speed) +
         side_effort(speed, c.right_breakaway, c.right_counts_per_mps, c.breakaway_speed);
}
}  // namespace

TEST(WheelMixer, StopsForZeroAndNegligibleCommands)
{
  for (const double linear : {0.0, 0.009, -0.009}) {
    for (const double angular : {0.0, 0.019, -0.019}) {
      const Mix mix = mix_wheels(linear, angular, 50.0, WheelCalibration{});
      EXPECT_EQ(mix.counts.left, 0);
      EXPECT_EQ(mix.counts.right, 0);
      EXPECT_EQ(mix.turn_limited, 0);
    }
  }
}

TEST(WheelMixer, SmallCommandsRampContinuouslyToZero)
{
  const WheelCalibration c;
  // Just above the threshold, the effort is a small share of breakaway, not a step to it.
  const Mix creep = mix_wheels(0.011, 0.0, 0.0, c);
  EXPECT_LT(creep.counts.left, c.left_breakaway / 3.0);
  EXPECT_GT(creep.counts.left, 0);
  // From the breakaway speed up, both sides get the full breakaway count plus the speed term.
  const Mix floor = mix_wheels(approach_floor, 0.0, 0.0, c);
  EXPECT_EQ(floor.counts.left, std::lround(c.left_breakaway + c.left_counts_per_mps * approach_floor));
  EXPECT_EQ(floor.counts.right, std::lround(c.right_breakaway + c.right_counts_per_mps * approach_floor));
  // No step larger than the slope between neighbouring requests.
  int previous = 0;
  for (double speed = 0.011; speed < 0.06; speed += 0.001) {
    const int left = mix_wheels(speed, 0.0, 0.0, c).counts.left;
    EXPECT_LE(left - previous, (previous == 0 ? 30 : 4));
    previous = left;
  }
}

TEST(WheelMixer, StraightEffortIsMonotonicAndReverseMirrorsForward)
{
  const WheelCalibration c;
  int previous_left = 0, previous_right = 0;
  for (double speed = 0.01; speed < 8.0; speed += 0.005) {
    const Mix forward = mix_wheels(speed, 0.0, 0.0, c);
    const Mix reverse = mix_wheels(-speed, 0.0, 0.0, c);
    EXPECT_EQ(forward.counts.left, -reverse.counts.left);
    EXPECT_EQ(forward.counts.right, -reverse.counts.right);
    EXPECT_GE(forward.counts.left, previous_left);
    EXPECT_GE(forward.counts.right, previous_right);
    EXPECT_LE(forward.counts.left, max_wheel_command);
    previous_left = forward.counts.left;
    previous_right = forward.counts.right;
  }
}

// Regression: the old breakaway compensation added the inner side's shortfall to the outer side too, so a
// yaw correction at constant speed raised the total effort by up to 50 % and the robot surged. Moving counts
// below the inner side's breakaway would surge it too: that side stops while the outer side speeds up.
TEST(WheelMixer, ConstantSpeedWithLargeYawCorrectionsKeepsTheStraightBudget)
{
  const WheelCalibration c;
  for (const double speed : {0.02, approach_floor, cruise, 0.12, 0.5}) {
    const double budget = straight_budget(speed, c);
    for (const double sign : {1.0, -1.0}) {
      for (double angular = -turn_rate; angular <= turn_rate + 1e-9; angular += 0.05) {
        for (double trim = -max_turn_trim; trim <= max_turn_trim; trim += 20.0) {
          const Mix mix = mix_wheels(sign * speed, angular, trim, c);
          const double left = sign * mix.counts.left;   // In the direction of travel.
          const double right = sign * mix.counts.right;
          EXPECT_LE(left + right, budget + 1.0);
          // The inner side eases off to its breakaway share, never below it.
          const double ramp = std::min(1.0, speed / c.breakaway_speed);
          EXPECT_GE(left, c.left_breakaway * ramp - 1.0);
          EXPECT_GE(right, c.right_breakaway * ramp - 1.0);
          EXPECT_LE(left, max_wheel_command);
          EXPECT_LE(right, max_wheel_command);
        }
      }
    }
  }
}

TEST(WheelMixer, CounterclockwiseRequestsFavorTheRightSideInBothDirections)
{
  const WheelCalibration c;
  // Fast enough that the inner side has room above breakaway for the whole turn.
  for (const double speed : {0.5, -0.5}) {
    const Mix straight = mix_wheels(speed, 0.0, 0.0, c);
    const Mix turning = mix_wheels(speed, 0.15, 0.0, c);  // 22.5 counts
    const Mix trimmed = mix_wheels(speed, 0.0, 20.0, c);
    // right - left grows by about twice the turn counts, forward and in reverse. Each side's share follows its
    // slope, and the side that would add effort is trimmed back to the other side's share.
    const int straight_diff = straight.counts.right - straight.counts.left;
    EXPECT_EQ(turning.turn_limited, 0);
    EXPECT_GT(turning.counts.right - turning.counts.left, straight_diff + 35);
    EXPECT_GT(trimmed.counts.right - trimmed.counts.left, straight_diff + 30);
  }
}

TEST(WheelMixer, ReportsWhichTurnDidNotFit)
{
  const WheelCalibration c;
  // At the approach floor the inner side has about 3 counts above breakaway to give.
  EXPECT_EQ(mix_wheels(approach_floor, 0.0, 2.0, c).turn_limited, 0);
  EXPECT_EQ(mix_wheels(approach_floor, 0.0, 20.0, c).turn_limited, 1);
  EXPECT_EQ(mix_wheels(approach_floor, 2.0, 0.0, c).turn_limited, 1);
  EXPECT_EQ(mix_wheels(approach_floor, -2.0, 0.0, c).turn_limited, -1);
  EXPECT_EQ(mix_wheels(-approach_floor, 2.0, 0.0, c).turn_limited, 1);
  // Turning in place up to the serial limit.
  EXPECT_EQ(mix_wheels(0.0, turn_rate, 0.0, c).turn_limited, 0);
  EXPECT_EQ(mix_wheels(0.0, 3.0, 0.0, c).turn_limited, 1);
  EXPECT_EQ(mix_wheels(0.0, -3.0, 0.0, c).turn_limited, -1);
  // A trim against a turn in place cannot make a side push the wrong way.
  const Mix countered = mix_wheels(0.0, turn_rate, -500.0, c);
  EXPECT_EQ(countered.turn_limited, -1);
  EXPECT_LE(countered.counts.left, 0);
  EXPECT_GE(countered.counts.right, 0);
}

TEST(WheelMixer, TurningInPlaceDrivesBothSidesInOppositeDirections)
{
  const WheelCalibration c;
  for (const double sign : {1.0, -1.0}) {
    const Mix pivot = mix_wheels(0.0, sign * turn_rate, 0.0, c);
    EXPECT_LT(sign * pivot.counts.left, -c.left_breakaway);
    EXPECT_GT(sign * pivot.counts.right, c.right_breakaway);
    // Below the breakaway turn rate the effort is a share of breakaway.
    const Mix slow = mix_wheels(0.0, sign * 0.03, 0.0, c);
    EXPECT_LT(std::abs(slow.counts.right), c.right_breakaway * 0.5);
  }
}

// Skid steering needs far more effort to start a turn in place than to roll straight, so the two breakaways
// are set separately.
TEST(WheelMixer, TurningInPlaceUsesItsOwnBreakaway)
{
  WheelCalibration c;
  c.left_breakaway = 28.0;
  c.right_breakaway = 28.0;
  c.left_turn_breakaway = 100.0;
  c.right_turn_breakaway = 90.0;
  const Mix pivot = mix_wheels(0.0, turn_rate, 0.0, c);
  EXPECT_LT(pivot.counts.left, -c.left_turn_breakaway);
  EXPECT_GT(pivot.counts.right, c.right_turn_breakaway);
  const Mix drive = mix_wheels(cruise, 0.0, 0.0, c);
  EXPECT_LT(drive.counts.left, c.left_turn_breakaway);
  EXPECT_GT(drive.counts.left, c.left_breakaway);
}

// The sides have different counts_per_mps. Equal turn counts would spin the right side faster than the left,
// so a turn in place would creep forward and a left turn while driving would speed the robot up.
TEST(WheelMixer, TurnsChangeBothWheelSpeedsByTheSameAmount)
{
  const WheelCalibration c;
  const auto speed_above_breakaway = [](int counts, double breakaway, double counts_per_mps) {
      return std::copysign(std::abs(counts) - breakaway, counts) / counts_per_mps;
    };
  for (const double sign : {1.0, -1.0}) {
    const Mix pivot = mix_wheels(0.0, sign * turn_rate, 0.0, c);
    const double left = speed_above_breakaway(pivot.counts.left, c.left_breakaway, c.left_counts_per_mps);
    const double right = speed_above_breakaway(pivot.counts.right, c.right_breakaway, c.right_counts_per_mps);
    EXPECT_NEAR(left + right, 0.0, 0.02);  // one count of rounding on each side
    EXPECT_GT(sign * right, 0.5);

    const double speed = 0.5;
    const Mix turning = mix_wheels(speed, sign * 0.15, 0.0, c);
    const double chassis =
      (speed_above_breakaway(turning.counts.left, c.left_breakaway, c.left_counts_per_mps) +
      speed_above_breakaway(turning.counts.right, c.right_breakaway, c.right_counts_per_mps)) / 2.0;
    EXPECT_LE(chassis, speed + 0.01);
    EXPECT_GT(chassis, speed - 0.05);
  }
}

TEST(WheelMixer, SaturationKeepsTheWheelRatio)
{
  const WheelCalibration c;
  // The left side reaches 300 first. Faster requests drive at that speed with the same ratio.
  const double limit = (300.0 - c.left_breakaway) / c.left_counts_per_mps;
  const double ratio = (c.right_breakaway + c.right_counts_per_mps * limit) / 300.0;
  for (const double speed : {limit, 6.0, 50.0}) {
    const Mix fast = mix_wheels(speed, 0.0, 0.0, c);
    EXPECT_EQ(fast.counts.left, 300);
    EXPECT_NEAR(fast.counts.right / 300.0, ratio, 0.01);
  }
  const double speed = 6.0;
  const Mix mix = mix_wheels(speed, 0.0, 0.0, c);
  // A turn at saturation cuts the turn, not the speed: the pair stays within the limit.
  const Mix turning = mix_wheels(speed, 1.0, 0.0, c);
  EXPECT_LE(turning.counts.right, 300);
  EXPECT_LE(turning.counts.left + turning.counts.right, mix.counts.left + mix.counts.right + 1);
}

TEST(WheelMixer, StopsForNonFiniteInputs)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (const Mix mix : {mix_wheels(inf, 0.0, 0.0, WheelCalibration{}), mix_wheels(0.1, nan, 0.0, WheelCalibration{}),
                        mix_wheels(0.1, 0.0, inf, WheelCalibration{})}) {
    EXPECT_EQ(mix.counts.left, 0);
    EXPECT_EQ(mix.counts.right, 0);
  }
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
    for (int i = 0; i < 20; ++i) trim = loop.update(sign * turn_rate, 0.0, 0.05, max_turn_trim);
    EXPECT_GT(sign * trim, 30.0);
    for (int i = 0; i < 200; ++i) trim = loop.update(sign * turn_rate, 0.0, 0.05, max_turn_trim);
    EXPECT_NEAR(sign * trim, max_turn_trim, 1e-9);
    for (int i = 0; i < 40; ++i) trim = loop.update(sign * turn_rate, sign * 1.0, 0.05, max_turn_trim);
    EXPECT_LT(sign * trim, 0.0);
    EXPECT_FALSE(loop.faulted());
  }
}

TEST(YawRateLoop, StaysWithinTheLimitItIsGiven)
{
  YawRateLoop loop;
  double trim = 0.0;
  for (int i = 0; i < 400; ++i) trim = loop.update(0.2, -0.05, 0.05, 40.0);
  EXPECT_NEAR(trim, 40.0, 1e-9);
  EXPECT_NEAR(loop.integral(), 40.0, 1e-9);
}

// Regression: the integral kept growing while the wheels could not deliver more turn, then overshot.
TEST(YawRateLoop, DoesNotWindUpWhileTheTurnIsLimited)
{
  YawRateLoop loop;
  for (int i = 0; i < 100; ++i) {
    loop.update(0.2, 0.0, 0.05, max_turn_trim);
    loop.hold(1);  // The wheels could not deliver more counterclockwise turn.
  }
  EXPECT_NEAR(loop.integral(), 0.0, 1e-9);
  // It still integrates away from the limit.
  for (int i = 0; i < 10; ++i) {
    loop.update(0.0, 0.2, 0.05, max_turn_trim);
    loop.hold(1);
  }
  EXPECT_LT(loop.integral(), 0.0);
  // And toward it once the limit clears.
  YawRateLoop clear;
  for (int i = 0; i < 10; ++i) {
    clear.update(0.2, 0.0, 0.05, max_turn_trim);
    clear.hold(0);
  }
  EXPECT_GT(clear.integral(), 0.0);
}

TEST(YawRateLoop, TurnsItselfOffWhenTheGyroSignIsWrong)
{
  YawRateLoop loop;
  double trim = 0.0;
  for (int i = 0; i < 10; ++i) trim = loop.update(turn_rate, -0.5, 0.05, max_turn_trim);
  EXPECT_TRUE(loop.faulted());
  EXPECT_EQ(trim, 0.0);
  EXPECT_EQ(loop.update(turn_rate, 0.0, 0.05, max_turn_trim), 0.0);
}
