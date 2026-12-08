#pragma once

#include <cmath>
#include <functional>
#include <utility>

#include "wheel_mixer.hpp"
#include "yaw_rate_loop.hpp"

namespace motor_interface
{
struct LoopSettings
{
    double period = 0.05;           // s between wheel commands
    double command_timeout = 0.5;   // s. Stop without a fresh velocity command. The Arduino stops after 0.5 s too.
    double imu_timeout = 0.2;       // s. Turn off yaw feedback without fresh gyro data.
    double max_drive_trim = 40.0;   // counts of yaw correction while driving
    double max_turn_trim = 120.0;   // counts of yaw correction while turning in place
    bool yaw_feedback = true;
    // Longest pause, in s, with the wheels at zero between turning in place and driving. It ends early once
    // the gyro shows the turn has stopped (below settled_yaw_rate, rad/s).
    double turn_handoff = 0.4;
    double settled_yaw_rate = 0.05;
    // Make the other end of the chassis the front. Turning base_link by 180° reverses its speed but not its
    // yaw rate, so this negates the linear command only. Inverting both motors would reverse turns too.
    bool reverse_drive = false;
};

enum class Motion {stopped, forward, reverse, turn_left, turn_right};

inline Motion motion_of(double linear, double angular)
{
    if (stops_wheels(linear, angular)) return Motion::stopped;
    if (std::abs(linear) >= min_linear) return linear > 0.0 ? Motion::forward : Motion::reverse;
    return angular > 0.0 ? Motion::turn_left : Motion::turn_right;
}

// Turns velocity commands into wheel counts for the serial link. Times are in seconds on a steady clock.
// Kept free of ROS so the tests can drive it with a mock serial sink.
class MotorLoop
{
public:
    using Sink = std::function<void(int left, int right)>;

    MotorLoop(const WheelCalibration & calibration, const LoopSettings & settings, Sink sink)
    : calibration_(calibration), settings_(settings), sink_(std::move(sink)) {}

    // A velocity command from the collision monitor. One that stops the wheels is written at once, so a
    // protective stop does not wait for the next tick. Others are written at the next tick.
    void command(double linear, double angular, double now)
    {
        if (!std::isfinite(linear) || !std::isfinite(angular)) {
            stop();
            return;
        }
        if (settings_.reverse_drive) linear = -linear;
        linear_ = linear;
        angular_ = angular;
        last_command_ = now;
        has_command_ = true;
        if (motion_of(linear, angular) == Motion::stopped) {
            stop();
            has_command_ = true;  // Keep writing zero until the command times out.
            last_command_ = now;
        }
    }

    // Gyro yaw rate about gravity, counterclockwise positive. Non-finite readings are ignored.
    void imu(double yaw_rate, double now)
    {
        if (!std::isfinite(yaw_rate)) return;
        // Smooth over a few samples to reduce vibration. Start over after a gap.
        yaw_rate_ = imu_fresh(now) ? yaw_rate_ + 0.2 * (yaw_rate - yaw_rate_) : yaw_rate;
        last_imu_ = now;
        has_imu_ = true;
    }

    void tick(double now)
    {
        if (!has_command_ || now - last_command_ >= settings_.command_timeout) {
            has_command_ = false;
            stop();
            return;
        }
        const Motion motion = motion_of(linear_, angular_);
        if (motion != motion_) {
            yaw_loop_.reset();  // Start, stop, reversal and a change between driving and turning in place.
            // Turning in place spins the outer side fast. Driving gives that side little more than breakaway,
            // so it would coast down slowly and push the robot forward while the other side brakes. Stop both
            // sides first.
            handoff_until_ = turning(motion_) && !turning(motion) && motion != Motion::stopped ?
                             now + settings_.turn_handoff : -HUGE_VAL;
        }
        motion_ = motion;
        if (motion == Motion::stopped) {
            write(0, 0);
            return;
        }
        if (now < handoff_until_) {
            if (!imu_fresh(now) || std::abs(yaw_rate_) >= settings_.settled_yaw_rate) {
                write(0, 0);
                return;
            }
            handoff_until_ = -HUGE_VAL;
        }

        trim_ = 0.0;
        imu_missing_ = false;
        if (settings_.yaw_feedback) {
            if (imu_fresh(now)) {
                const bool driving = motion == Motion::forward || motion == Motion::reverse;
                const double limit = driving ? settings_.max_drive_trim : settings_.max_turn_trim;
                trim_ = yaw_loop_.update(angular_, yaw_rate_, settings_.period, limit);
            } else {
                yaw_loop_.reset();
                imu_missing_ = true;
            }
        }
        const Mix mix = mix_wheels(linear_, angular_, trim_, calibration_);
        yaw_loop_.hold(mix.turn_limited);
        write(mix.counts.left, mix.counts.right);
    }

    // Status for logging.
    double trim() const {return trim_;}
    double yaw_rate() const {return yaw_rate_;}
    bool imu_missing() const {return imu_missing_;}
    bool feedback_faulted() const {return yaw_loop_.faulted();}
    Motion motion() const {return motion_;}
    WheelCounts last() const {return last_;}

private:
    bool imu_fresh(double now) const {return has_imu_ && now - last_imu_ < settings_.imu_timeout;}
    static bool turning(Motion motion) {return motion == Motion::turn_left || motion == Motion::turn_right;}

    void stop()
    {
        has_command_ = false;
        yaw_loop_.reset();
        trim_ = 0.0;
        motion_ = Motion::stopped;
        write(0, 0);
    }

    void write(int left, int right)
    {
        last_ = {left, right};
        sink_(left, right);
    }

    WheelCalibration calibration_;
    LoopSettings settings_;
    Sink sink_;
    YawRateLoop yaw_loop_;
    double linear_ = 0.0;
    double angular_ = 0.0;
    double last_command_ = 0.0;
    bool has_command_ = false;
    double yaw_rate_ = 0.0;
    double last_imu_ = 0.0;
    bool has_imu_ = false;
    double trim_ = 0.0;
    bool imu_missing_ = false;
    Motion motion_ = Motion::stopped;
    double handoff_until_ = -HUGE_VAL;
    WheelCounts last_{0, 0};
};
}  // namespace motor_interface
