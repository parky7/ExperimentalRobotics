#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

#include "motor_loop.hpp"

using motor_interface::LoopSettings;
using motor_interface::MotorLoop;
using motor_interface::WheelCalibration;
using motor_interface::WheelCounts;
using motor_interface::mix_wheels;
using motor_interface::side_effort;

namespace
{
constexpr double no_gyro = std::numeric_limits<double>::quiet_NaN();

// Records every line the loop would write to the Arduino.
class MotorLoopTest : public ::testing::Test
{
protected:
  MotorLoopTest() : loop(calibration, settings, [this](int left, int right) {written.push_back({left, right});}) {}

  // Advances 5 ms steps until `until`: the gyro every step if given, the command at 10 Hz unless `quiet`,
  // and the 20 Hz loop.
  void drive(double linear, double angular, double until, double gyro = no_gyro, bool quiet = false)
  {
    while (now + 0.005 <= until + 1e-9) {
      now += 0.005;
      ++step;
      if (std::isfinite(gyro)) loop.imu(gyro, now);
      if (!quiet && step % 20 == 1) loop.command(linear, angular, now);
      if (step % 10 == 0) loop.tick(now);
    }
  }

  void idle(double until, double gyro = no_gyro) {drive(0.0, 0.0, until, gyro, true);}

  WheelCounts last() const {return written.back();}
  bool stopped() const {return !written.empty() && last().left == 0 && last().right == 0;}
  WheelCounts open_loop(double linear, double angular) const
  {
    return mix_wheels(linear, angular, 0.0, calibration).counts;
  }

  WheelCalibration calibration;
  LoopSettings settings;
  std::vector<WheelCounts> written;
  double now = 0.0;
  long step = 0;
  MotorLoop loop;
};
}  // namespace

TEST_F(MotorLoopTest, ZeroCommandsAreWrittenImmediately)
{
  drive(0.08, 0.0, 1.0, 0.0);
  ASSERT_TRUE(!stopped());
  const std::size_t before = written.size();
  loop.command(0.0, 0.0, now);  // A collision-monitor stop, between ticks.
  ASSERT_EQ(written.size(), before + 1);
  EXPECT_TRUE(stopped());
  drive(0.0, 0.0, now + 0.5, 0.0);
  EXPECT_TRUE(stopped());
}

TEST_F(MotorLoopTest, NonFiniteCommandsStopImmediately)
{
  drive(0.08, 0.0, 0.5, 0.0);
  ASSERT_TRUE(!stopped());
  loop.command(std::numeric_limits<double>::quiet_NaN(), 0.0, now);
  EXPECT_TRUE(stopped());
  idle(1.0, 0.0);
  EXPECT_TRUE(stopped());
}

// reverse_drive makes the other end the front: base_link turned by 180°. Its speed reverses, its yaw rate does not,
// so each command must match the normal loop given the opposite speed and the same turn.
TEST_F(MotorLoopTest, ReverseDriveSwapsTheFrontButKeepsTheTurnDirection)
{
  LoopSettings reversed_settings = settings;
  reversed_settings.reverse_drive = true;
  std::vector<WheelCounts> reversed_written;
  MotorLoop reversed(calibration, reversed_settings,
                     [&](int left, int right) {reversed_written.push_back({left, right});});
  // Speed, turn rate, gyro.
  const double commands[][3] = {
    {0.08, 0.0, 0.0}, {0.08, 0.1, 0.06}, {0.0, 0.25, 0.2}, {-0.06, -0.1, -0.05}, {0.0, -0.25, -0.2}, {0.0, 0.0, 0.0},
  };
  for (const auto & c : commands) {
    for (int i = 0; i < 20; ++i) {
      now += 0.05;
      loop.imu(c[2], now);
      reversed.imu(c[2], now);
      loop.command(-c[0], c[1], now);
      reversed.command(c[0], c[1], now);
      loop.tick(now);
      reversed.tick(now);
    }
    ASSERT_EQ(written.size(), reversed_written.size());
    EXPECT_EQ(last().left, reversed_written.back().left) << c[0] << ", " << c[1];
    EXPECT_EQ(last().right, reversed_written.back().right) << c[0] << ", " << c[1];
    if (c[0] > 0.0) {  // Forward runs both motors backward.
      EXPECT_LT(reversed_written.back().left, 0);
      EXPECT_LT(reversed_written.back().right, 0);
    }
    if (c[0] == 0.0 && c[1] > 0.0) {  // A left turn in place is still a left turn.
      EXPECT_LT(reversed_written.back().left, 0);
      EXPECT_GT(reversed_written.back().right, 0);
    }
  }
  EXPECT_FALSE(reversed.feedback_faulted());
}

// The outer side spins fast while turning in place. Driving straight after it would let that side coast on and
// push the robot forward, so both sides stop first: until the gyro settles, for at most turn_handoff.
TEST_F(MotorLoopTest, StopsTheTurnBeforeDriving)
{
  drive(0.0, 0.25, 1.0, 0.25);
  ASSERT_TRUE(!stopped());
  drive(0.05, 0.1, 1.2, 0.25);  // Still turning by the gyro.
  EXPECT_TRUE(stopped());
  drive(0.05, 0.1, 1.3, 0.0);   // Settled.
  EXPECT_TRUE(!stopped());
  EXPECT_GT(last().left, 0);
  EXPECT_GT(last().right, 0);

  // The gyro goes quiet, so the pause runs its full length. The new command reaches the loop by 2.55 s.
  drive(0.0, -0.25, 2.5, -0.25);
  ASSERT_TRUE(!stopped());
  drive(0.05, 0.0, 2.5 + settings.turn_handoff - 0.06);
  EXPECT_TRUE(stopped());
  drive(0.05, 0.0, 2.5 + settings.turn_handoff + 0.11);
  EXPECT_TRUE(!stopped());

  // Starting to drive from rest does not wait.
  idle(4.0, 0.0);
  drive(0.05, 0.0, 4.06, 0.0);
  EXPECT_TRUE(!stopped());
}

// Host-side watchdog. The firmware watchdog has its own test in uno_watchdog_test.cpp.
TEST_F(MotorLoopTest, StopsWhenCommandsExpire)
{
  drive(0.08, 0.0, 0.2, 0.0);
  const double last_command = 0.1 * std::floor((now - 0.005) / 0.1) + 0.005;
  idle(last_command + 0.45, 0.0);
  EXPECT_FALSE(stopped());
  idle(last_command + 0.55, 0.0);
  EXPECT_TRUE(stopped());
  idle(3.0, 0.0);
  EXPECT_TRUE(stopped());
}

TEST_F(MotorLoopTest, CollisionMonitorReductionsLowerTheEffort)
{
  drive(0.08, 0.05, 1.0, 0.05);
  const WheelCounts full = last();
  int previous = full.left + full.right;
  for (const double scale : {0.75, 0.5, 0.25, 0.1}) {
    drive(0.08 * scale, 0.05 * scale, now + 0.3, 0.05 * scale);
    EXPECT_LT(last().left + last().right, previous);
    previous = last().left + last().right;
  }
}

TEST_F(MotorLoopTest, ConstantSpeedWithLargeYawCorrectionsStaysWithinTheStraightBudget)
{
  const double speed = 0.08;
  const double budget =
    side_effort(speed, calibration.left_breakaway, calibration.left_counts_per_mps, calibration.breakaway_speed) +
    side_effort(speed, calibration.right_breakaway, calibration.right_counts_per_mps, calibration.breakaway_speed);
  // The gyro swings hard both ways while the request stays straight.
  for (int i = 0; i < 40; ++i) {
    drive(speed, 0.0, now + 0.1, (i / 5) % 2 ? 0.4 : -0.4);
    EXPECT_LE(last().left + last().right, budget + 1.0);
    EXPECT_GE(last().left, 0);
    EXPECT_GE(last().right, 0);
    EXPECT_LE(std::abs(loop.trim()), settings.max_drive_trim + 1e-9);
  }
}

TEST_F(MotorLoopTest, SaturatedSteeringDoesNotWindUp)
{
  // Ask for a turn the wheels cannot deliver at the approach floor while the gyro reads nothing.
  drive(0.05, 3.0, 3.0, 0.0);
  // Once the request is met, no stored trim pushes the turn further.
  drive(0.05, 0.1, now + 0.2, 0.1);
  EXPECT_LT(std::abs(loop.trim()), 1.0);
}

TEST_F(MotorLoopTest, StopReversalAndStaleGyroResetTheFeedback)
{
  // Fast enough that the inner side has room above breakaway for the trim.
  const double fast = 1.0;
  const auto build_up = [&](double linear) {
      drive(linear, 0.15, now + 2.0, 0.0);  // The chassis does not turn, so the trim grows.
      EXPECT_GT(std::abs(loop.trim()), 20.0);
      drive(linear, 0.15, now + 0.2, 0.15);  // Then the gyro agrees: no error, only stored trim.
      EXPECT_GT(std::abs(loop.trim()), 20.0);
    };

  // Reversal.
  build_up(fast);
  drive(-fast, 0.15, now + 0.1, 0.15);
  EXPECT_NEAR(last().left, open_loop(-fast, 0.15).left, 1);
  EXPECT_NEAR(last().right, open_loop(-fast, 0.15).right, 1);

  // Stop.
  build_up(fast);
  drive(0.0, 0.0, now + 0.1, 0.15);
  drive(fast, 0.15, now + 0.1, 0.15);
  EXPECT_NEAR(last().left, open_loop(fast, 0.15).left, 1);

  // Stale gyro: feedback turns off and the wheels get the open-loop mix.
  build_up(fast);
  drive(fast, 0.15, now + 0.3);  // No gyro samples.
  EXPECT_TRUE(loop.imu_missing());
  EXPECT_EQ(loop.trim(), 0.0);
  EXPECT_EQ(last().left, open_loop(fast, 0.15).left);
  // When the gyro returns, the loop starts from zero.
  drive(fast, 0.15, now + 0.1, 0.15);
  EXPECT_FALSE(loop.imu_missing());
  EXPECT_NEAR(last().left, open_loop(fast, 0.15).left, 1);
}

TEST_F(MotorLoopTest, TurningInPlaceGetsMoreTrimThanDriving)
{
  drive(0.0, 0.25, 10.0, 0.0);
  EXPECT_NEAR(loop.trim(), settings.max_turn_trim, 1e-9);
  drive(1.0, 0.05, 20.0, 0.0);  // Room above breakaway for the whole trim.
  EXPECT_NEAR(loop.trim(), settings.max_drive_trim, 1e-9);
}

namespace
{
// Calibration from the 2026-12-08 floor: about 110 counts to start from rest, far less to keep rolling.
class StartKickTest : public ::testing::Test
{
protected:
  StartKickTest()
  {
    calibration.left_breakaway = calibration.right_breakaway = 30.0;
    calibration.left_counts_per_mps = calibration.right_counts_per_mps = 110.0;
    calibration.breakaway_speed = 0.08;
    settings.yaw_feedback = false;
    settings.start_kick = 110.0;
    settings.start_kick_time = 0.15;
  }

  // Runs the loop like the fixture above, and records each tick's time with what it wrote.
  void drive(MotorLoop & loop, double linear, double angular, double until)
  {
    while (now + 0.005 <= until + 1e-9) {
      now += 0.005;
      ++step;
      if (step % 20 == 1) loop.command(linear, angular, now);
      if (step % 10 == 0) {
        loop.tick(now);
        ticks.push_back({now, loop.last()});
      }
    }
  }

  // Ticks written in [from, to).
  std::vector<WheelCounts> between(double from, double to) const
  {
    std::vector<WheelCounts> out;
    for (const auto & [time, counts] : ticks) {
      if (time >= from - 1e-9 && time < to - 1e-9) out.push_back(counts);
    }
    return out;
  }

  // Largest left-side effort written in [from, to). Commands arrive at 10 Hz and ticks run at 20 Hz, so the
  // first tick after a change can still carry the previous command.
  int peak(double from, double to) const
  {
    int most = 0;
    for (const auto & c : between(from, to)) most = std::max(most, std::abs(c.left));
    return most;
  }

  MotorLoop make() {return MotorLoop(calibration, settings, [](int, int) {});}
  WheelCounts rolling(double linear) const {return mix_wheels(linear, 0.0, 0.0, calibration).counts;}

  WheelCalibration calibration;
  LoopSettings settings;
  double now = 0.0;
  long step = 0;
  std::vector<std::pair<double, WheelCounts>> ticks;
};
}  // namespace

TEST_F(StartKickTest, KicksFromRestThenDropsToTheRollingEffort)
{
  MotorLoop loop = make();
  drive(loop, 0.10, 0.0, 1.0);
  const auto kick = between(0.0, 0.15);
  ASSERT_FALSE(kick.empty());
  for (const auto & c : kick) {
    EXPECT_EQ(c.left, 110);
    EXPECT_EQ(c.right, 110);
  }
  const WheelCounts after = rolling(0.10);
  EXPECT_EQ(after.left, 41);  // 30 + 110 x 0.10
  for (const auto & c : between(0.20, 1.0)) {
    EXPECT_EQ(c.left, after.left);
    EXPECT_EQ(c.right, after.right);
  }
}

TEST_F(StartKickTest, KicksAgainAfterAStopOrASlowDown)
{
  MotorLoop loop = make();
  drive(loop, 0.10, 0.0, 1.0);
  drive(loop, 0.0, 0.0, 1.5);  // Stop.
  const double restart = now;
  drive(loop, 0.10, 0.0, 2.5);
  EXPECT_EQ(peak(restart, restart + 0.2), 110);

  // A smoother ramp down below breakaway_speed, where the robot may stop, then back up.
  drive(loop, 0.05, 0.0, 3.0);
  EXPECT_EQ(ticks.back().second.left, rolling(0.05).left);  // No kick below breakaway_speed.
  const double rise = now;
  drive(loop, 0.10, 0.0, 3.5);
  EXPECT_EQ(peak(rise, rise + 0.2), 110);
}

TEST_F(StartKickTest, KicksInReverseAndWhenTheRampReachesBreakawaySpeed)
{
  MotorLoop loop = make();
  drive(loop, -0.12, 0.0, 0.5);
  EXPECT_EQ(between(0.0, 0.1).front().left, -110);  // From rest the first command is already in place.
  EXPECT_EQ(ticks.back().second.left, rolling(-0.12).left);

  // A velocity-smoother ramp from rest: no kick until the command reaches breakaway_speed.
  MotorLoop ramped = make();
  ticks.clear();
  drive(ramped, 0.0, 0.0, now + 0.5);
  for (double speed = 0.02; speed < 0.105; speed += 0.02) {
    const double from = now;
    drive(ramped, speed, 0.0, now + 0.3);
    const int most = peak(from, now);
    if (speed < calibration.breakaway_speed - 1e-9) {
      EXPECT_EQ(most, rolling(speed).left) << speed;
    } else if (speed < 0.09) {
      EXPECT_EQ(most, 110) << speed;  // The first command at breakaway_speed or more.
    } else {
      EXPECT_EQ(most, rolling(speed).left) << speed;  // Kicked already.
    }
  }
}

TEST_F(StartKickTest, LeavesTurnsInPlaceAndSlowDrivesAlone)
{
  MotorLoop loop = make();
  drive(loop, 0.0, 0.25, 0.5);
  const WheelCounts turn = mix_wheels(0.0, 0.25, 0.0, calibration).counts;
  for (const auto & c : between(0.0, 0.5)) {
    EXPECT_EQ(c.left, turn.left);
    EXPECT_EQ(c.right, turn.right);
  }
  MotorLoop slow = make();
  ticks.clear();
  drive(slow, 0.05, 0.0, now + 0.5);
  for (const auto & [time, c] : ticks) EXPECT_EQ(c.left, rolling(0.05).left);
}

TEST_F(StartKickTest, OffByDefault)
{
  settings.start_kick = LoopSettings{}.start_kick;
  MotorLoop loop = make();
  drive(loop, 0.10, 0.0, 0.5);
  for (const auto & [time, c] : ticks) EXPECT_EQ(c.left, rolling(0.10).left);
}
