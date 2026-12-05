#pragma once

#include <algorithm>
#include <cmath>

namespace motor_interface
{
struct WheelCalibration
{
    // Counts at which each wheel just starts to turn with the robot on the floor.
    double left_breakaway = 94.0;
    double right_breakaway = 80.0;
    // Counts each side adds per rad/s of requested yaw rate.
    double turn_gain = 150.0;
    double left_turn_scale = 1.0;
    double right_turn_scale = 1.0;
};

struct WheelCounts
{
    int left;
    int right;
};

constexpr double max_wheel_command = 300.0;

// The motors are open loop, so a wheel needs its breakaway counts before it moves at all.
// Start from there and add counts with speed, so that slow requests turn the wheels slowly.
inline double add_breakaway(double counts, double breakaway)
{
    constexpr double deadzone = 5.0;
    return std::abs(counts) < deadzone ? 0.0 : counts + std::copysign(breakaway, counts);
}

inline WheelCounts mix_wheels(double linear, double angular, const WheelCalibration & calibration)
{
    // The left motor needs more counts than the right to drive straight.
    constexpr double left_counts_per_mps = 288.0;
    constexpr double right_counts_per_mps = 244.8;
    const double turn = calibration.turn_gain * angular;
    double left = add_breakaway(
        left_counts_per_mps * linear - calibration.left_turn_scale * turn, calibration.left_breakaway);
    double right = add_breakaway(
        right_counts_per_mps * linear + calibration.right_turn_scale * turn, calibration.right_breakaway);

    if (!std::isfinite(left) || !std::isfinite(right)) return {0, 0};

    // Preserve the wheel ratio when either side reaches the serial command limit.
    const double peak = std::max(std::abs(left), std::abs(right));
    if (peak > max_wheel_command) {
        left *= max_wheel_command / peak;
        right *= max_wheel_command / peak;
    }
    return {static_cast<int>(std::lround(left)), static_cast<int>(std::lround(right))};
}
}  // namespace motor_interface
