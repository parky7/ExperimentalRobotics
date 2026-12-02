#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/bool.hpp"

#include <chrono>
#include <functional>
#include <cmath>

class MotionCommand : public rclcpp::Node
{
public:
    MotionCommand() : Node("motion_command")
    {
        rclcpp::QoS qos_profile(1); // history depth
        qos_profile.reliability(rclcpp::ReliabilityPolicy::BestEffort);
        running_ = false;
        state_ = 0;
        elapsed_time_ = 0.0;

        // Prescribed speeds
        linear_speed_ = 0.5;
        angular_speed_ = 1.0;

        // Predefined motion sequence
        distance_1_ = 2.09;
        turn_angle_ = 5.8/0.75 / 2.0;
        distance_2_ = 4.75;

        // Execution durations
        linear_time_1_ = distance_1_ / linear_speed_;
        rotation_time_ = abs(turn_angle_ / 3 * angular_speed_);
        linear_time_2_ = distance_2_ / linear_speed_;
        wait_time = 2.0;

        auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();

        cmd_vel_publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", qos);

        start_subscriber_ = this->create_subscription<std_msgs::msg::Bool>(
            "start_motion",
            qos_profile,
            std::bind(&MotionCommand::start_callback, this, std::placeholders::_1));

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&MotionCommand::command_loop, this));

        RCLCPP_INFO(this->get_logger(), "Motion Command Node Started");
    }

private:
    void start_callback(const std_msgs::msg::Bool::SharedPtr msg)
    {
        if (msg->data)
        {
            running_ = true;
            state_ = 1;
            elapsed_time_ = 0.0;

            RCLCPP_INFO(this->get_logger(), "Motion Sequence Started");
        }
        else
        {
            running_ = false;
            state_ = 6;
            elapsed_time_ = 0.0;

            RCLCPP_INFO(this->get_logger(), "Motion Sequence Stopped");
        }
    }

    void command_loop()
    {
        geometry_msgs::msg::Twist command;

        command.linear.x = 0.0;
        command.angular.z = 0.0;

        // Wait until START is received
        // if (!running_ && state_ != 0)
        // {
        //     cmd_vel_publisher_->publish(command);
        //     return;
        // }

        // 1. Move forward
        if (state_ == 1)
        {
            command.linear.x = linear_speed_;
            command.angular.z = 0.0;

            if (elapsed_time_ >= linear_time_1_)
            {
                state_ = 2;
                elapsed_time_ = 0.0;

                RCLCPP_INFO(this->get_logger(), "Linear Motion Complete");
            }
        } else if (state_ == 2) {
            command.linear.x = 0.0;
            command.linear.y = 0.0;
            if(elapsed_time_ >= wait_time){
                state_ = 3;
                elapsed_time_ = 0.0;
            }
        } else if (state_ == 3) {
            command.linear.x = 0.0;
            command.angular.z = angular_speed_;
            if(elapsed_time_ >= rotation_time_){
                state_ = 4;
                elapsed_time_ = 0.0;
                RCLCPP_INFO(this->get_logger(), "Angular Motion Complete");
            }
        } else if (state_ == 4) {
            command.linear.x = 0.0;
            command.linear.y = 0.0;
            if(elapsed_time_ >= wait_time){
                state_ = 5;
                elapsed_time_ = 0.0;
            }
        } else if (state_ == 5) {
            command.linear.x = linear_speed_;
            command.angular.z = 0.0;

            if (elapsed_time_ >= linear_time_2_)
            {
                state_ = 6;
                elapsed_time_ = 0.0;

                RCLCPP_INFO(this->get_logger(), "Linear Motion Complete");
            }
        } else if (state_ == 6) {
            command.linear.x = 0.0;
            command.linear.y = 0.0;
            if(elapsed_time_ >= wait_time){
                state_ = 0;
                elapsed_time_ = 0.0;
            }
        }else if (state_ == 0) {
            //RCLCPP_INFO(this->get_logger(), "NOT RUNNING");
            return;
        }

        

        cmd_vel_publisher_->publish(command);

        elapsed_time_ += 0.1;
    }

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_publisher_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr start_subscriber_;
    rclcpp::TimerBase::SharedPtr timer_;

    bool running_;
    int state_;

    double elapsed_time_;

    double linear_speed_;
    double angular_speed_;

    double distance_1_;
    double distance_2_;
    double turn_angle_;

    double linear_time_1_;
    double linear_time_2_;
    double rotation_time_;
    double wait_time;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MotionCommand>());
    rclcpp::shutdown();

    return 0;
}