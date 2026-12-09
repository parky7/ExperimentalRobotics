#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include <cerrno>
#include <cmath>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <chrono>
#include <exception>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <system_error>
#include "geometry_msgs/msg/twist.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "motor_loop.hpp"

class MotorInterface : public rclcpp::Node
{
public:
    MotorInterface() : Node("motor_interface")
    {
        using motor_interface::max_wheel_command;
        motor_interface::WheelCalibration calibration;
        calibration.left_breakaway = declare_number("left_breakaway", calibration.left_breakaway, 1.0, max_wheel_command);
        calibration.right_breakaway = declare_number("right_breakaway", calibration.right_breakaway, 1.0, max_wheel_command);
        calibration.left_counts_per_mps =
            declare_number("left_counts_per_mps", calibration.left_counts_per_mps, 0.0, 1000.0);
        calibration.right_counts_per_mps =
            declare_number("right_counts_per_mps", calibration.right_counts_per_mps, 0.0, 1000.0);
        calibration.left_turn_breakaway =
            declare_number("left_turn_breakaway", calibration.left_turn_breakaway, 1.0, max_wheel_command);
        calibration.right_turn_breakaway =
            declare_number("right_turn_breakaway", calibration.right_turn_breakaway, 1.0, max_wheel_command);
        calibration.breakaway_speed = declare_number("breakaway_speed", calibration.breakaway_speed, 0.01, 0.5);
        calibration.breakaway_turn_rate =
            declare_number("breakaway_turn_rate", calibration.breakaway_turn_rate, 0.02, 1.0);
        calibration.turn_gain = declare_number("turn_gain", calibration.turn_gain, 1.0, max_wheel_command);
        calibration.left_turn_scale = declare_number("left_turn_scale", calibration.left_turn_scale, 0.1, 10.0);
        calibration.right_turn_scale = declare_number("right_turn_scale", calibration.right_turn_scale, 0.1, 10.0);

        motor_interface::LoopSettings settings;
        settings.max_drive_trim = declare_number("max_drive_trim", settings.max_drive_trim, 0.0, max_wheel_command);
        settings.max_turn_trim = declare_number("max_turn_trim", settings.max_turn_trim, 0.0, max_wheel_command);
        settings.yaw_feedback = declare_parameter("yaw_feedback", true);
        settings.turn_handoff = declare_number("turn_handoff", settings.turn_handoff, 0.0, 2.0);
        settings.settled_yaw_rate = declare_number("settled_yaw_rate", settings.settled_yaw_rate, 0.0, 1.0);
        settings.start_kick = declare_number("start_kick", settings.start_kick, 0.0, max_wheel_command);
        settings.start_kick_time = declare_number("start_kick_time", settings.start_kick_time, 0.0, 1.0);
        rcl_interfaces::msg::ParameterDescriptor read_only;
        read_only.read_only = true;
        settings.reverse_drive = declare_parameter("reverse_drive", false, read_only);
        settings_ = settings;

        loop_ = std::make_unique<motor_interface::MotorLoop>(
            calibration, settings, [this](int left, int right) {send_command(left, right);});

        // Open the port before subscribing, so a failure cannot leave a half-started node.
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

        rclcpp::QoS qos_profile(1);
        qos_profile.reliability(rclcpp::ReliabilityPolicy::BestEffort);
        motor_subscriber_ = create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel", qos_profile, std::bind(&MotorInterface::motor_callback, this, std::placeholders::_1));
        if (settings.yaw_feedback) {
            imu_subscriber_ = create_subscription<sensor_msgs::msg::Imu>(
                "/imu/data", rclcpp::SensorDataQoS(),
                std::bind(&MotorInterface::imu_callback, this, std::placeholders::_1));
        }
        timer_ = create_wall_timer(
            std::chrono::duration<double>(settings.period), std::bind(&MotorInterface::command_loop, this));
        RCLCPP_INFO(get_logger(), "Motor Interface Started%s", settings.reverse_drive ?
                    ". reverse_drive: forward commands run the motors backward; turns are unchanged." : "");
        RCLCPP_INFO(get_logger(), "Rolling breakaway left=%.0f right=%.0f counts, start_kick=%.0f counts for %.2f s%s",
                    calibration.left_breakaway, calibration.right_breakaway, settings.start_kick,
                    settings.start_kick_time, settings.start_kick > 0.0 ? "" : " (off)");
    }

    ~MotorInterface() override
    {
        send_command(0, 0);
        close(serial_port_);
    }

private:
    using Clock = std::chrono::steady_clock;

    static double seconds()
    {
        return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
    }

    // Accepts whole numbers too, so a value written as 100 instead of 100.0 cannot stop the node.
    double declare_number(const std::string & name, double default_value, double min, double max)
    {
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.read_only = true;
        descriptor.dynamic_typing = true;
        const rclcpp::ParameterValue value =
            declare_parameter(name, rclcpp::ParameterValue(default_value), descriptor);
        double number;
        if (value.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
            number = value.get<double>();
        } else if (value.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
            number = static_cast<double>(value.get<int64_t>());
        } else {
            throw std::invalid_argument(name + " must be a number");
        }
        if (!std::isfinite(number) || number < min || number > max) {
            throw std::invalid_argument(
                name + " must be between " + std::to_string(min) + " and " + std::to_string(max));
        }
        return number;
    }

    void motor_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        loop_->command(msg->linear.x, msg->angular.z, seconds());
    }

    void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        const auto & w = msg->angular_velocity;
        const auto & a = msg->linear_acceleration;
        loop_->imu(motor_interface::yaw_rate_about_gravity(w.x, w.y, w.z, a.x, a.y, a.z), seconds());
    }

    void command_loop()
    {
        loop_->tick(seconds());
        if (loop_->imu_missing()) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                 "No recent /imu/data. Turning without yaw rate feedback.");
        }
        if (loop_->feedback_faulted()) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                                  "The gyro reports the opposite turn. Yaw rate feedback is off until restart.");
        }
        const auto wheels = loop_->last();
        RCLCPP_DEBUG(get_logger(), "gyro w=%.2f, trim=%.0f, wheels left=%d right=%d",
                     loop_->yaw_rate(), loop_->trim(), wheels.left, wheels.right);
    }

    void send_command(int left, int right)
    {
        const std::string command = std::to_string(left) + "," + std::to_string(right) + "\n";
        std::size_t sent = 0;
        while (sent < command.size()) {
            const auto count = write(serial_port_, command.data() + sent, command.size() - sent);
            if (count < 0 && errno == EINTR) continue;
            if (count <= 0) {
                RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                                      "Failed to write a complete motor command to /dev/ttyACM0");
                return;
            }
            sent += static_cast<std::size_t>(count);
        }
    }

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr motor_subscriber_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscriber_;
    rclcpp::TimerBase::SharedPtr timer_;
    int serial_port_ = -1;
    motor_interface::LoopSettings settings_;
    std::unique_ptr<motor_interface::MotorLoop> loop_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    int status = 0;
    try {
        rclcpp::spin(std::make_shared<MotorInterface>());
    } catch (const std::exception & error) {
        RCLCPP_ERROR(rclcpp::get_logger("motor_interface"), "Stopped: %s", error.what());
        status = 1;
    }
    rclcpp::shutdown();
    return status;
}
