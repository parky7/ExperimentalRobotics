#pragma once

#include <algorithm>
#include <cmath>

namespace motor_interface
{
// Yaw rate from a gyro in any mounting orientation. At rest an accelerometer reads +g along "up", so the
// rotation about that axis is the yaw rate, counterclockwise positive. Returns NaN without a gravity reading.
inline double yaw_rate_about_gravity(double gx, double gy, double gz, double ax, double ay, double az)
{
    const double gravity = std::hypot(ax, ay, az);
    if (!(gravity > 5.0 && gravity < 20.0)) return std::nan("");
    return (gx * ax + gy * ay + gz * az) / gravity;
}

// Adjusts the turn until the gyro reads the requested yaw rate. Floor friction decides how many counts a
// turn needs, so a fixed number either stalls or spins. Positive values are counterclockwise.
class YawRateLoop
{
public:
    // Returns the trim for mix_wheels, in counts, within +/- limit.
    double update(double requested, double measured, double dt, double limit)
    {
        last_step_ = 0.0;
        if (faulted_ || !(limit > 0.0)) return 0.0;
        // A gyro that keeps reading the opposite turn has the wrong sign, and feedback would speed it up.
        const bool opposite =
            std::abs(requested) > 0.1 && std::abs(measured) > 0.15 && requested * measured < 0.0;
        opposite_time_ = opposite ? opposite_time_ + dt : 0.0;
        if (opposite_time_ >= max_opposite_time) {
            faulted_ = true;
            integral_ = 0.0;
            return 0.0;
        }
        const double error = requested - measured;
        const double before = integral_;
        integral_ = std::clamp(integral_ + integral_gain * error * dt, -limit, limit);
        last_step_ = integral_ - before;
        return std::clamp(integral_ + proportional_gain * error, -limit, limit);
    }

    // Call with Mix::turn_limited after mixing. Undoes the last integration step if it pushed toward a turn
    // the wheels could not deliver, so the integral does not wind up while steering is saturated.
    void hold(int turn_limited)
    {
        if ((turn_limited > 0 && last_step_ > 0.0) || (turn_limited < 0 && last_step_ < 0.0)) {
            integral_ -= last_step_;
        }
        last_step_ = 0.0;
    }

    void reset()
    {
        integral_ = 0.0;
        opposite_time_ = 0.0;
        last_step_ = 0.0;
    }

    bool faulted() const {return faulted_;}
    double integral() const {return integral_;}

private:
    static constexpr double proportional_gain = 60.0;   // counts per rad/s
    static constexpr double integral_gain = 200.0;      // counts per rad
    static constexpr double max_opposite_time = 0.35;   // s
    double integral_ = 0.0;
    double last_step_ = 0.0;
    double opposite_time_ = 0.0;
    bool faulted_ = false;
};
}  // namespace motor_interface
