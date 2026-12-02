#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <chrono>
#include <functional>
#include <string>
#include <iostream>
#include "geometry_msgs/msg/twist.hpp"

class MotorInterface : public rclcpp::Node
{
public:
    MotorInterface() : Node("motor_interface")
    {
        rclcpp::QoS qos_profile(1); // history depth
        qos_profile.reliability(rclcpp::ReliabilityPolicy::BestEffort);

        left_speed_ = 0;
        right_speed_ = 0;

        motor_subscriber_ = this->create_subscription<geometry_msgs::msg::Twist>("cmd_vel", qos_profile, std::bind(&MotorInterface::motor_callback, this, std::placeholders::_1));

        serial_port_ = open("/dev/ttyACM0", O_RDWR);

        struct termios tty;
        tcgetattr(serial_port_, &tty);
        cfsetispeed(&tty, B115200);
        cfsetospeed(&tty, B115200);
        tty.c_cflag |= (CLOCAL | CREAD);
        tty.c_cflag |= CS8;
        tcsetattr(serial_port_, TCSANOW, &tty);

        timer_ = this->create_wall_timer(std::chrono::milliseconds(50), std::bind(&MotorInterface::command_loop, this));

        RCLCPP_INFO(this->get_logger(), "Motor Interface Started");
    }

private:
    void motor_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        linear_v = msg->linear.x;
        angular_v = msg->angular.z;
    }

    void command_loop()
    {
        double radius_m = 0.07;
        double wheel_seperation_m = 0.42;


        left_speed_= (int)(10 * (504/radius_m * (linear_v - wheel_seperation_m * 3*angular_v / 2 )));
        right_speed_ = (int)(10 * (504/radius_m * (linear_v + wheel_seperation_m * 3*angular_v / 2)));

        if (left_speed_ > 300) left_speed_ = 300;
        if (left_speed_ < 100 && left_speed_ > -100) left_speed_ = 150;
        if (left_speed_ < -300) left_speed_ = -300;
        if (right_speed_ > 300) right_speed_ = 300;
        if (right_speed_ < 100 && right_speed_ > -100) right_speed_ = 150;
        if (right_speed_ < -300) right_speed_ = -300;


        // RCLCPP_INFO(this->get_logger(), "Left: %d Right: %d", left_speed_, right_speed_);
        std::string command = std::to_string(left_speed_) + "," + std::to_string(right_speed_) + "\n";
        write(serial_port_, command.c_str(), command.length());
    }

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr motor_subscriber_;
    rclcpp::TimerBase::SharedPtr timer_;

    int left_speed_;
    int right_speed_;
    int serial_port_;
    double linear_v;
    double angular_v;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MotorInterface>());
    rclcpp::shutdown();
    return 0;
}