// C interface to the motor command loop, for route_sim.py. route_sim.py builds it with the system compiler.
// Built with -DOLD_MOTOR against the headers of an earlier commit, it reproduces that commit's
// arduino_interface loop instead, so both can be compared on the same simulated chassis.
#include <cmath>

#ifdef OLD_MOTOR
#include "wheel_mixer.hpp"
#include "yaw_rate_loop.hpp"
#else
#include "motor_loop.hpp"
#endif

extern "C" {
struct Calibration
{
    double left_breakaway, right_breakaway, left_counts_per_mps, right_counts_per_mps;
    double breakaway_speed, breakaway_turn_rate, turn_gain, left_turn_scale, right_turn_scale;
    double max_drive_trim, max_turn_trim;
    int yaw_feedback;
    double turn_handoff, settled_yaw_rate;
    double left_turn_breakaway, right_turn_breakaway;  // ignored by OLD_MOTOR, which turned from breakaway
};
}

namespace
{
#ifdef OLD_MOTOR
// arduino_interface.cpp before the fix: one driving mode for both directions, no anti-windup, zero commands
// written at the next tick.
struct Loop
{
    explicit Loop(const Calibration & c)
    {
        calibration.left_breakaway = c.left_breakaway;
        calibration.right_breakaway = c.right_breakaway;
        calibration.turn_gain = c.turn_gain;
        calibration.left_turn_scale = c.left_turn_scale;
        calibration.right_turn_scale = c.right_turn_scale;
        yaw_feedback = c.yaw_feedback != 0;
    }
    void command(double v, double w, double now)
    {
        linear = v;
        angular = w;
        last_command = now;
        has_command = std::isfinite(v) && std::isfinite(w);
    }
    void imu(double rate, double now)
    {
        if (!std::isfinite(rate)) return;
        yaw_rate = has_imu && now - last_imu < 0.2 ? yaw_rate + 0.2 * (rate - yaw_rate) : rate;
        last_imu = now;
        has_imu = true;
    }
    double yaw_trim(double now)
    {
        const bool driving = std::abs(linear) >= motor_interface::min_linear;
        const bool moving = driving || std::abs(angular) >= motor_interface::min_angular;
        const int m = !moving ? 0 : driving ? 2 : angular > 0.0 ? 1 : -1;
        if (m != mode) yaw_loop.reset();
        mode = m;
        if (!moving || !yaw_feedback) return 0.0;
        if (!has_imu || now - last_imu >= 0.2) {
            yaw_loop.reset();
            return 0.0;
        }
        return yaw_loop.update(angular, yaw_rate, 0.05);
    }
    void tick(double now)
    {
        if (!has_command || now - last_command >= 0.5) {
            has_command = false;
            yaw_loop.reset();
            left = right = 0;
            return;
        }
        trim = yaw_trim(now);
        const auto wheels = motor_interface::mix_wheels(linear, angular, trim, calibration);
        left = wheels.left;
        right = wheels.right;
    }
    motor_interface::WheelCalibration calibration;
    motor_interface::YawRateLoop yaw_loop;
    bool yaw_feedback = true;
    double linear = 0.0, angular = 0.0, last_command = 0.0, yaw_rate = 0.0, last_imu = 0.0, trim = 0.0;
    bool has_command = false, has_imu = false;
    int mode = 0, left = 0, right = 0;
};
#else
struct Loop
{
    explicit Loop(const Calibration & c)
    : loop(make_calibration(c), make_settings(c), [this](int l, int r) {left = l; right = r;}) {}

    static motor_interface::WheelCalibration make_calibration(const Calibration & c)
    {
        motor_interface::WheelCalibration w;
        w.left_breakaway = c.left_breakaway;
        w.right_breakaway = c.right_breakaway;
        w.left_counts_per_mps = c.left_counts_per_mps;
        w.right_counts_per_mps = c.right_counts_per_mps;
        w.breakaway_speed = c.breakaway_speed;
        w.breakaway_turn_rate = c.breakaway_turn_rate;
        w.turn_gain = c.turn_gain;
        w.left_turn_scale = c.left_turn_scale;
        w.right_turn_scale = c.right_turn_scale;
        w.left_turn_breakaway = c.left_turn_breakaway;
        w.right_turn_breakaway = c.right_turn_breakaway;
        return w;
    }
    static motor_interface::LoopSettings make_settings(const Calibration & c)
    {
        motor_interface::LoopSettings s;
        s.max_drive_trim = c.max_drive_trim;
        s.max_turn_trim = c.max_turn_trim;
        s.yaw_feedback = c.yaw_feedback != 0;
        s.turn_handoff = c.turn_handoff;
        s.settled_yaw_rate = c.settled_yaw_rate;
        return s;
    }
    void command(double v, double w, double now) {loop.command(v, w, now);}
    void imu(double rate, double now) {loop.imu(rate, now);}
    void tick(double now) {loop.tick(now); trim = loop.trim();}

    int left = 0, right = 0;
    double trim = 0.0;
    motor_interface::MotorLoop loop;
};
#endif
}  // namespace

extern "C" {
void * loop_create(const Calibration * c) {return new Loop(*c);}
void loop_destroy(void * loop) {delete static_cast<Loop *>(loop);}
void loop_command(void * loop, double v, double w, double now) {static_cast<Loop *>(loop)->command(v, w, now);}
void loop_imu(void * loop, double rate, double now) {static_cast<Loop *>(loop)->imu(rate, now);}
void loop_tick(void * loop, double now) {static_cast<Loop *>(loop)->tick(now);}
void loop_counts(void * loop, int * left, int * right)
{
    *left = static_cast<Loop *>(loop)->left;
    *right = static_cast<Loop *>(loop)->right;
}
double loop_trim(void * loop) {return static_cast<Loop *>(loop)->trim;}
}
