#pragma once

#include <cmath>
#include <system_error>

#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"

namespace motor_interface
{
struct WheelCommands
{
    double left;
    double right;
};

class WheelCalibration
{
public:
    static constexpr int serial_deadzone = 5;
    static constexpr int max_command = 300;

    explicit WheelCalibration(rclcpp::Node & node)
    {
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.read_only = true;
        left_turn_scale_ = node.declare_parameter("left_turn_scale", 1.0, descriptor);
        right_turn_scale_ = node.declare_parameter("right_turn_scale", 1.0, descriptor);
        if (!std::isfinite(left_turn_scale_) || left_turn_scale_ <= 0.0 ||
            !std::isfinite(right_turn_scale_) || right_turn_scale_ <= 0.0) {
            throw std::system_error(std::make_error_code(std::errc::invalid_argument),
                                    "Turn scales must be finite and positive");
        }
    }

    WheelCommands mix(double linear, double angular) const
    {
        constexpr double wheel_radius = 0.07;
        constexpr double wheel_separation = 0.42;
        constexpr double wheel_conversion = 504.0 / wheel_radius;
        constexpr double turn_gain = 0.037;
        const double turn = wheel_separation * 5.0 * angular / 2.0;
        return {
            wheel_conversion * (0.04 * linear - turn_gain * left_turn_scale_ * turn),
            wheel_conversion * (0.034 * linear + turn_gain * right_turn_scale_ * turn)
        };
    }

private:
    double left_turn_scale_;
    double right_turn_scale_;
};
}
