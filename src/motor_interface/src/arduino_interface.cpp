#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include <cerrno>
#include <cmath>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <chrono>
#include <functional>
#include <string>
#include <system_error>
#include "geometry_msgs/msg/twist.hpp"
#include "wheel_mixer.hpp"

class MotorInterface : public rclcpp::Node
{
public:
    MotorInterface() : Node("motor_interface")
    {
        calibration_.left_breakaway = declare_calibration("left_breakaway", calibration_.left_breakaway);
        calibration_.right_breakaway = declare_calibration("right_breakaway", calibration_.right_breakaway);
        calibration_.turn_gain = declare_calibration("turn_gain", calibration_.turn_gain);
        calibration_.left_turn_scale = declare_calibration("left_turn_scale", calibration_.left_turn_scale);
        calibration_.right_turn_scale = declare_calibration("right_turn_scale", calibration_.right_turn_scale);

        rclcpp::QoS qos_profile(1); // history depth
        qos_profile.reliability(rclcpp::ReliabilityPolicy::BestEffort);

        motor_subscriber_ = this->create_subscription<geometry_msgs::msg::Twist>("cmd_vel", qos_profile, std::bind(&MotorInterface::motor_callback, this, std::placeholders::_1));

        timer_ = this->create_wall_timer(std::chrono::milliseconds(50), std::bind(&MotorInterface::command_loop, this));

        serial_port_ = open("/dev/ttyACM0", O_RDWR | O_NOCTTY);
        if (serial_port_ == -1) {
            throw std::system_error(errno, std::generic_category(), "Opening /dev/ttyACM0");
        }

        struct termios tty{};
        if (tcgetattr(serial_port_, &tty) == -1 ||
            cfsetispeed(&tty, B115200) == -1 || cfsetospeed(&tty, B115200) == -1) {
            const int error = errno;
            close(serial_port_);
            throw std::system_error(error, std::generic_category(), "Reading serial settings or setting baud rate");
        }
        tty.c_cflag |= CLOCAL | CREAD | CS8;
        if (tcsetattr(serial_port_, TCSANOW, &tty) == -1) {
            const int error = errno;
            close(serial_port_);
            throw std::system_error(error, std::generic_category(), "Applying serial settings");
        }
        RCLCPP_INFO(this->get_logger(), "Motor Interface Started");
    }

    ~MotorInterface() override
    {
        send_command(0, 0);
        close(serial_port_);
    }

private:
    using Clock = std::chrono::steady_clock;
    static constexpr std::chrono::milliseconds command_timeout{500};

    double declare_calibration(const std::string & name, double default_value)
    {
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.read_only = true;
        const double value = declare_parameter(name, default_value, descriptor);
        if (!std::isfinite(value) || value <= 0.0 || value > motor_interface::max_wheel_command) {
            throw std::system_error(std::make_error_code(std::errc::invalid_argument),
                                    name + " must be positive and at most 300");
        }
        return value;
    }

    void motor_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        linear_v_ = msg->linear.x;
        angular_v_ = msg->angular.z;
        last_command_ = Clock::now();
        has_command_ = std::isfinite(linear_v_) && std::isfinite(angular_v_);
    }

    void command_loop()
    {
        if (!has_command_ || Clock::now() - last_command_ >= command_timeout) {
            has_command_ = false;
            send_command(0, 0);
            return;
        }

        const auto wheels = motor_interface::mix_wheels(linear_v_, angular_v_, calibration_);
        send_command(wheels.left, wheels.right);
    }

    void send_command(int left, int right)
    {
        const std::string command = std::to_string(left) + "," + std::to_string(right) + "\n";
        std::size_t sent = 0;
        while (sent < command.size()) {
            const auto count = write(serial_port_, command.data() + sent, command.size() - sent);
            if (count < 0 && errno == EINTR) continue;
            if (count <= 0) {
                RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                      "Failed to write a complete motor command to /dev/ttyACM0");
                return;
            }
            sent += static_cast<std::size_t>(count);
        }
        RCLCPP_DEBUG(this->get_logger(), "Wrote wheel commands left=%d right=%d", left, right);
    }

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr motor_subscriber_;
    rclcpp::TimerBase::SharedPtr timer_;

    int serial_port_;
    motor_interface::WheelCalibration calibration_;
    double linear_v_ = 0.0;
    double angular_v_ = 0.0;
    Clock::time_point last_command_{};
    bool has_command_ = false;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<MotorInterface>());
    } catch (const std::system_error & error) {
        RCLCPP_ERROR(rclcpp::get_logger("motor_interface"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
