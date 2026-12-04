#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "wheel_calibration.hpp"

using geometry_msgs::msg::Twist;
using motor_interface::WheelCalibration;
using motor_interface::WheelCommands;

class DriveCommandFilter : public rclcpp::Node
{
public:
    DriveCommandFilter() : Node("drive_command_filter")
    {
        const WheelCalibration calibration(*this);
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.read_only = true;
        const auto drive = declare_parameter<int64_t>("min_drive_wheel_command", 80, descriptor);
        const auto pivot = declare_parameter<int64_t>("min_pivot_wheel_command", 100, descriptor);
        min_linear_ = minimum_velocity(drive, calibration.mix(1.0, 0.0));
        min_angular_ = minimum_velocity(pivot, calibration.mix(0.0, 1.0));
        max_velocity_ = declare_parameter("max_velocity", std::vector<double>{0.5, 0.0, 2.5}, descriptor);
        min_velocity_ = declare_parameter("min_velocity", std::vector<double>{-0.5, 0.0, -2.5}, descriptor);
        if (max_velocity_.size() != 3 || min_velocity_.size() != 3) {
            throw std::invalid_argument("Expected velocity limits for linear x, linear y and angular z");
        }
        for (const auto axis : {0, 2}) {
            if (!std::isfinite(max_velocity_[axis]) || max_velocity_[axis] < 0.0 ||
                !std::isfinite(min_velocity_[axis]) || min_velocity_[axis] > 0.0) {
                throw std::invalid_argument("Velocity limits must be finite and include zero");
            }
        }

        publisher_ = create_publisher<Twist>("drive_request", rclcpp::QoS(1));
        subscription_ = create_subscription<Twist>("cmd_vel_smoothed", rclcpp::QoS(1),
            [this](const Twist::SharedPtr msg) { publish_request(*msg); });
    }

private:
    static double minimum_velocity(int64_t counts, const WheelCommands & unit)
    {
        const double weaker = std::min(std::abs(unit.left), std::abs(unit.right));
        const double stronger = std::max(std::abs(unit.left), std::abs(unit.right));
        if (!std::isfinite(stronger) || weaker <= 0.0 || counts < WheelCalibration::serial_deadzone ||
            counts > WheelCalibration::max_command * (weaker / stronger)) {
            throw std::invalid_argument("Wheel minimum must be at least 5 counts and achievable "
                                        "on both sides within the 300-count limit at these trims");
        }
        // The Arduino interface truncates to whole counts. Aim in the middle of the count.
        const double velocity = (static_cast<double>(counts) + 0.5) / weaker;
        if (!std::isfinite(velocity)) {
            throw std::invalid_argument("Wheel trim is too small to reach the command minimum");
        }
        return velocity;
    }

    double fraction_of_limit(double value, std::size_t axis) const
    {
        if (value == 0.0) {
            return 0.0;
        }
        const double limit = value > 0.0 ? max_velocity_[axis] : -min_velocity_[axis];
        return limit > 0.0 ? std::abs(value) / limit : std::numeric_limits<double>::infinity();
    }

    void publish_request(const Twist & input)
    {
        Twist request;
        const double linear = input.linear.x;
        const double angular = input.angular.z;
        if (std::isfinite(linear) && std::isfinite(angular)) {
            // On an arc, share the effort between translation and rotation to preserve curvature.
            const double fraction = std::abs(linear) / min_linear_ + std::abs(angular) / min_angular_;
            if (fraction > 0.0) {
                const double divisor = std::max({
                    std::min(1.0, fraction), fraction_of_limit(linear, 0), fraction_of_limit(angular, 2)
                });
                request.linear.x = linear / divisor;
                request.angular.z = angular / divisor;
            }
        }
        publisher_->publish(request);
    }

    double min_linear_;
    double min_angular_;
    std::vector<double> min_velocity_;
    std::vector<double> max_velocity_;
    rclcpp::Publisher<Twist>::SharedPtr publisher_;
    rclcpp::Subscription<Twist>::SharedPtr subscription_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<DriveCommandFilter>());
    } catch (const std::exception & error) {
        RCLCPP_ERROR(rclcpp::get_logger("drive_command_filter"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
