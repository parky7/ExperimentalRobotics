#pragma once

#include <algorithm>
#include <cmath>

namespace motor_interface
{
// Unverified baselines. nav2_params.yaml sets the values in use. See "Calibrate the motors" in
// src/waypoint_navigation/README.md for the measurements that replace them.
struct WheelCalibration
{
    // Counts at which each side starts the robot rolling straight from rest.
    double left_breakaway = 100.0;
    double right_breakaway = 90.0;
    // Counts each side adds per m/s of requested straight speed. The left motor needs more than the right.
    double left_counts_per_mps = 63.0;
    double right_counts_per_mps = 49.0;
    // Counts at which each side starts a turn in place. Skid steering needs far more than rolling straight, so
    // this is separate from the driving breakaway.
    double left_turn_breakaway = 100.0;
    double right_turn_breakaway = 90.0;
    // Requests at or above these get the full breakaway count. Slower requests get a proportional share, so a
    // stop ramp lowers the effort to zero instead of dropping it from breakaway in one step.
    double breakaway_speed = 0.04;      // m/s
    double breakaway_turn_rate = 0.12;  // rad/s, for turning in place
    // Counts per rad/s of requested yaw rate, for a side with the mean counts_per_mps. Each side gets this in
    // proportion to its own counts_per_mps, so both sides change speed by the same amount and a turn in place
    // does not creep forward.
    double turn_gain = 150.0;
    double left_turn_scale = 1.0;
    double right_turn_scale = 1.0;
};

struct WheelCounts
{
    int left;
    int right;
};

struct Mix
{
    WheelCounts counts;
    // +1 when the wheels delivered less counterclockwise turn than requested, -1 for clockwise, 0 when the
    // whole turn fit. YawRateLoop does not integrate further in a direction that did not fit.
    int turn_limited;
};

constexpr double max_wheel_command = 300.0;
constexpr double min_linear = 0.01;   // m/s. Slower requests count as no linear motion.
constexpr double min_angular = 0.02;  // rad/s

// Straight-driving effort of one side for a speed or turn-rate magnitude. Zero at zero, continuous and
// increasing, with the full breakaway count from `breakaway_at` up.
inline double side_effort(double magnitude, double breakaway, double counts_per_unit, double breakaway_at)
{
    return breakaway * std::min(1.0, magnitude / breakaway_at) + counts_per_unit * magnitude;
}

// A side's share of the turn counts: its counts_per_mps over the mean of both sides.
inline double slope_share(double counts_per_mps, const WheelCalibration & calibration)
{
    const double mean = (calibration.left_counts_per_mps + calibration.right_counts_per_mps) / 2.0;
    return calibration.left_counts_per_mps > 0.0 && calibration.right_counts_per_mps > 0.0 ?
           counts_per_mps / mean : 1.0;
}

inline bool stops_wheels(double linear, double angular)
{
    return std::abs(linear) < min_linear && std::abs(angular) < min_angular;
}

// Both sides push in the direction of travel while driving, and in opposite directions while turning in place.
// yaw_trim is the extra counterclockwise turn, in counts, requested by YawRateLoop.
//
// While driving, a turn moves counts from the inner side to the outer side. The pair never adds up to more
// than straight driving at the same speed, and the inner side never drops below its breakaway share, so
// steering and yaw corrections cannot surge the robot. The turn is cut, not the speed, when the inner side
// has no counts above breakaway left to give or the outer side reaches the serial limit.
inline Mix mix_wheels(double linear, double angular, double yaw_trim, const WheelCalibration & calibration)
{
    if (!std::isfinite(linear) || !std::isfinite(angular) || !std::isfinite(yaw_trim) ||
        stops_wheels(linear, angular))
    {
        return {{0, 0}, 0};
    }
    const double turn = calibration.turn_gain * angular + yaw_trim;  // counts, counterclockwise positive
    const double sl = calibration.left_turn_scale * slope_share(calibration.left_counts_per_mps, calibration);
    const double sr = calibration.right_turn_scale * slope_share(calibration.right_counts_per_mps, calibration);
    double left, right, applied;

    if (std::abs(linear) >= min_linear) {
        const double direction = std::copysign(1.0, linear);
        // Above the speed at which either side reaches the serial limit, drive at that speed. Both sides keep
        // their straight-driving ratio and never decrease as the request grows.
        const auto limit_speed = [&](double breakaway, double counts_per_mps) {
                return counts_per_mps > 0.0 ? (max_wheel_command - breakaway) / counts_per_mps : HUGE_VAL;
            };
        const double speed = std::min({std::abs(linear),
            limit_speed(calibration.left_breakaway, calibration.left_counts_per_mps),
            limit_speed(calibration.right_breakaway, calibration.right_counts_per_mps)});
        const double straight_left = side_effort(
            speed, calibration.left_breakaway, calibration.left_counts_per_mps, calibration.breakaway_speed);
        const double straight_right = side_effort(
            speed, calibration.right_breakaway, calibration.right_counts_per_mps, calibration.breakaway_speed);
        // Turn counts in the direction of travel: taken from the left side, given to the right side. The
        // inner side keeps its share of breakaway and gives up only the counts above it, so the speed the
        // outer side gains matches what the inner side loses and the robot does not speed up. A sharper turn
        // is cut here; the controller turns in place for those.
        const double ramp = std::min(1.0, speed / calibration.breakaway_speed);
        const double spare_left = straight_left - calibration.left_breakaway * ramp;
        const double spare_right = straight_right - calibration.right_breakaway * ramp;
        const double wanted = direction * turn;
        const double highest = std::min(spare_left / sl, (max_wheel_command - straight_right) / sr);
        const double lowest = std::max(-spare_right / sr, (straight_left - max_wheel_command) / sl);
        const double moved = std::clamp(wanted, lowest, highest);
        applied = direction * moved;
        left = straight_left - sl * moved;
        right = straight_right + sr * moved;
        // Unequal slopes or turn scales would otherwise add effort. Take any excess from the outer side.
        const double excess = left + right - (straight_left + straight_right);
        if (excess > 0.0) {
            (moved > 0.0 ? right : left) -= excess;
        }
        left *= direction;
        right *= direction;
    } else {
        const double direction = std::copysign(1.0, angular);
        const double rate = std::abs(angular);
        const double ramp = std::min(1.0, rate / calibration.breakaway_turn_rate);
        const double base_left = calibration.left_turn_breakaway * ramp;
        const double base_right = calibration.right_turn_breakaway * ramp;
        // Turn counts on each side, in the requested direction.
        const double wanted = direction * turn;
        const double highest = std::min((max_wheel_command - base_left) / sl, (max_wheel_command - base_right) / sr);
        const double lowest = std::max(-base_left / sl, -base_right / sr);
        const double moved = std::clamp(wanted, lowest, highest);
        applied = direction * moved;
        left = -direction * (base_left + sl * moved);
        right = direction * (base_right + sr * moved);
    }

    int limited = 0;
    if (applied < turn - 1e-9) {
        limited = 1;
    } else if (applied > turn + 1e-9) {
        limited = -1;
    }
    return {{static_cast<int>(std::lround(left)), static_cast<int>(std::lround(right))}, limited};
}
}  // namespace motor_interface
