
#include <cmath>
#include <memory>
#include <functional>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "nav_msgs/msg/odometry.hpp"

// 新增 TF 头文件
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/transform_broadcaster.h"

class WheelOdometryNode : public rclcpp::Node
{
public:
    WheelOdometryNode() : Node("wheel_odometry_node")
    {
        joint_sub_ =
            create_subscription<sensor_msgs::msg::JointState>(
                "/joint_states",
                rclcpp::SensorDataQoS(),
                std::bind(
                    &WheelOdometryNode::joint_callback,
                    this,
                    std::placeholders::_1));

        odom_pub_ =
            create_publisher<nav_msgs::msg::Odometry>(
                "/wheel/odom", 10);

        // 新增：初始化 TF 广播器
        tf_broadcaster_ =
            std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        RCLCPP_INFO(
            get_logger(),
            "Wheel odometry and TF node started");
    }

private:
    const double wheel_radius_ = 0.1;
    const double wheel_separation_ = 0.34;
    

    double x_ = 0.0;
    double y_ = 0.0;
    double theta_ = 0.0;
    double last_publish_time_ = -1.0;

    double last_time_ = 0.0;
    bool initialized_ = false;

    rclcpp::Subscription<
        sensor_msgs::msg::JointState>::SharedPtr joint_sub_;

    rclcpp::Publisher<
        nav_msgs::msg::Odometry>::SharedPtr odom_pub_;

    // 新增：TF 广播器成员变量
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    void joint_callback(
        const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        double left_speed = 0.0;
        double right_speed = 0.0;

        bool found_left = false;
        bool found_right = false;

        // 获取左右轮实际转速
        for (std::size_t i = 0; i < msg->name.size(); ++i)
        {
            if (i >= msg->velocity.size())
                continue;

            if (msg->name[i] == "left_wheel_joint")
            {
                left_speed = msg->velocity[i];
                found_left = true;
            }

            if (msg->name[i] == "right_wheel_joint")
            {
                right_speed = msg->velocity[i];
                found_right = true;
            }
        }

        if (!found_left || !found_right ||
            !std::isfinite(left_speed) ||
            !std::isfinite(right_speed))
        {
            return;
        }

        // 获取仿真时间
        double current_time =
            msg->header.stamp.sec +
            msg->header.stamp.nanosec * 1e-9;

        if (!initialized_)
        {
            last_time_ = current_time;
            initialized_ = true;
            return;
        }

        double dt = current_time - last_time_;
        last_time_ = current_time;

        if (dt <= 0.0 || dt > 0.5)
            return;

        // 差速正运动学
        double v =
            wheel_radius_ *
            (right_speed + left_speed) / 2.0;

        double w =
            wheel_radius_ *
            (right_speed - left_speed) /
            wheel_separation_;

        // 中点积分
        double theta_mid = theta_ + w * dt / 2.0;

        x_ += v * std::cos(theta_mid) * dt;
        y_ += v * std::sin(theta_mid) * dt;
        theta_ += w * dt;

        theta_ = std::atan2(
            std::sin(theta_), std::cos(theta_));

        // =========================
        // 1. 发布里程计消息
        // =========================
        
        // 限制里程计发布频率为约 50Hz
        if (current_time >= last_publish_time_ &&
            current_time - last_publish_time_ < 0.02)
        {
            return;
        }

        last_publish_time_ = current_time;
        
        nav_msgs::msg::Odometry odom;

        odom.header.stamp = msg->header.stamp;
        odom.header.frame_id = "odom";
        odom.child_frame_id = "base_footprint";

        odom.pose.pose.position.x = x_;
        odom.pose.pose.position.y = y_;

        odom.pose.pose.orientation.z =
            std::sin(theta_ / 2.0);

        odom.pose.pose.orientation.w =
            std::cos(theta_ / 2.0);

        odom.twist.twist.linear.x = v;
        odom.twist.twist.angular.z = w;

        // 轮式里程计速度协方差
        odom.twist.covariance[0] = 0.0025;   // Vx
        odom.twist.covariance[7] = 0.01;     // Vy
        odom.twist.covariance[14] = 1000.0;  // Vz
        odom.twist.covariance[21] = 1000.0;  // Wx
        odom.twist.covariance[28] = 1000.0;  // Wy
        odom.twist.covariance[35] = 0.04;    // Wz

        odom_pub_->publish(odom);

        // =========================
        // 2. 新增：发布动态 TF
        // =========================

        geometry_msgs::msg::TransformStamped transform;

        transform.header = odom.header;
        transform.child_frame_id = odom.child_frame_id;

        // 平移
        transform.transform.translation.x = x_;
        transform.transform.translation.y = y_;
        transform.transform.translation.z = 0.0;

        // 旋转
        transform.transform.rotation =
            odom.pose.pose.orientation;

        // 广播坐标变换
        //tf_broadcaster_->sendTransform(transform);

        RCLCPP_INFO_THROTTLE(
            get_logger(),
            *get_clock(),
            1000,
            "x=%.3f y=%.3f theta=%.1f deg | v=%.2f w=%.2f",
            x_, y_, theta_ * 180.0 / 3.14159265,
            v, w);
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<WheelOdometryNode>();

    rclcpp::spin(node);

    rclcpp::shutdown();

    return 0;
}
