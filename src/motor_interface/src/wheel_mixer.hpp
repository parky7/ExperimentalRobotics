#pragma once

#include <algorithm>
#include <cmath>

namespace motor_interface
{
struct WheelCalibration
{
    // Counts at which each side just starts to turn with the robot on the floor.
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
constexpr double min_linear = 0.02;   // m/s. Slower requests count as turning in place.
constexpr double min_angular = 0.02;  // rad/s

// Both sides are always driven. They push in the direction of travel while driving, and in opposite
// directions while turning in place. An unpowered side drags its wheels and stalls the turn.
// yaw_trim is the extra counterclockwise turn, in counts, requested by YawRateLoop.
inline WheelCounts mix_wheels(
    double linear, double angular, double yaw_trim, const WheelCalibration & calibration)
{
    // The left motor needs more counts than the right to drive straight.
    constexpr double left_counts_per_mps = 118.0;
    constexpr double right_counts_per_mps = 100.0;
    const bool driving = std::abs(linear) >= min_linear;
    if (!driving && std::abs(angular) < min_angular) return {0, 0};

    const double turn = calibration.turn_gain * angular + yaw_trim;
    const double left_turn = calibration.left_turn_scale * turn;
    const double right_turn = calibration.right_turn_scale * turn;
    double left, right;
    if (driving) {
        const double direction = std::copysign(1.0, linear);
        // Counts in the direction of travel.
        left = calibration.left_breakaway + left_counts_per_mps * std::abs(0.7* linear) - direction * left_turn;
        right = calibration.right_breakaway + right_counts_per_mps * std::abs(0.7 * linear) + direction * right_turn;
        // Keep the inner side moving and give the rest of the turn to the outer side.
        const double left_short = std::max(0.0, calibration.left_breakaway - left);
        const double right_short = std::max(0.0, calibration.right_breakaway - right);
        left = direction * (left + left_short + right_short);
        right = direction * (right + right_short + left_short);
    } else {
        const double direction = std::copysign(1.0, angular);
        left = -direction * std::max(0.0, calibration.left_breakaway + direction * left_turn);
        right = direction * std::max(0.0, calibration.right_breakaway + direction * right_turn);
    }

    if (!std::isfinite(left) || !std::isfinite(right)) return {0, 0};

    // Preserve the wheel ratio when either side reaches the serial command limit.
    const double peak = std::max(std::abs(left), std::abs(right));
    if (peak > max_wheel_command) {
        left *= max_wheel_command / peak;
        right *= max_wheel_command / peak;
        if (driving) {  // Scaling must not stop the inner side.
            left = std::copysign(std::max(std::abs(left), calibration.left_breakaway), linear);
            right = std::copysign(std::max(std::abs(right), calibration.right_breakaway), linear);
        }
    }
    return {static_cast<int>(std::lround(left)), static_cast<int>(std::lround(right))};
}
}  // namespace motor_interface
