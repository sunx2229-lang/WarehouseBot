
#include <chrono>
#include <memory>
#include <functional>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/float64.hpp"

using namespace std::chrono_literals;

class DiffDriveNode : public rclcpp::Node
{
public:
    DiffDriveNode() : Node("diff_drive_node")
    {
        // 左轮速度发布者
        left_pub_ = this->create_publisher<std_msgs::msg::Float64>(
            "/warehouse_robot/left_wheel/cmd_vel", 10);

        // 右轮速度发布者
        right_pub_ = this->create_publisher<std_msgs::msg::Float64>(
            "/warehouse_robot/right_wheel/cmd_vel", 10);

        // 订阅机器人运动指令
        cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel",
            10,
            std::bind(
                &DiffDriveNode::cmd_callback,
                this,
                std::placeholders::_1));

        // 定时发送速度，超时自动停车
        timer_ = this->create_wall_timer(
            100ms,
            std::bind(&DiffDriveNode::control_loop, this));

        RCLCPP_INFO(this->get_logger(), "Diff drive node started");
    }

private:
    const double wheel_radius_ = 0.1;
    const double wheel_separation_ = 0.34;

    double left_speed_ = 0.0;
    double right_speed_ = 0.0;

    std::chrono::steady_clock::time_point last_cmd_ =
        std::chrono::steady_clock::now();

    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr left_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr right_pub_;

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;

    rclcpp::TimerBase::SharedPtr timer_;

    void cmd_callback(
        const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        double v = msg->linear.x;
        double w = msg->angular.z;

        // 差速逆运动学
        left_speed_ =
            (v - w * wheel_separation_ / 2.0) / wheel_radius_;

        right_speed_ =
            (v + w * wheel_separation_ / 2.0) / wheel_radius_;

        last_cmd_ = std::chrono::steady_clock::now();

        RCLCPP_INFO(
            this->get_logger(),
            "v=%.2f w=%.2f | left=%.2f right=%.2f",
            v, w, left_speed_, right_speed_);
    }

    void control_loop()
    {
        // 超过 500ms 未收到指令，自动停车
        if (std::chrono::steady_clock::now() - last_cmd_ > 500ms)
        {
            left_speed_ = 0.0;
            right_speed_ = 0.0;
        }

        std_msgs::msg::Float64 left_msg;
        std_msgs::msg::Float64 right_msg;

        left_msg.data = left_speed_;
        right_msg.data = right_speed_;

        left_pub_->publish(left_msg);
        right_pub_->publish(right_msg);
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<DiffDriveNode>();

    rclcpp::spin(node);

    rclcpp::shutdown();

    return 0;
}
