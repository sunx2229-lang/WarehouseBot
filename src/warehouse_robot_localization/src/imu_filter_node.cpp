
#include <memory>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

class ImuFilterNode : public rclcpp::Node
{
public:
    ImuFilterNode() : Node("imu_filter_node")
    {
        imu_pub_ =
            create_publisher<sensor_msgs::msg::Imu>(
                "/imu/data", 10);

        imu_sub_ =
            create_subscription<sensor_msgs::msg::Imu>(
                "/imu",
                rclcpp::SensorDataQoS(),
                [this](sensor_msgs::msg::Imu::SharedPtr msg)
                {
                    imu_callback(msg);
                });

        RCLCPP_INFO(
            get_logger(),
            "IMU processing node started");
    }

private:
    rclcpp::Subscription<
        sensor_msgs::msg::Imu>::SharedPtr imu_sub_;

    rclcpp::Publisher<
        sensor_msgs::msg::Imu>::SharedPtr imu_pub_;

    void imu_callback(
        const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        // 检查角速度是否有效
        if (!std::isfinite(msg->angular_velocity.x) ||
            !std::isfinite(msg->angular_velocity.y) ||
            !std::isfinite(msg->angular_velocity.z))
        {
            return;
        }

        // 保留原始测量、时间戳和坐标系
        sensor_msgs::msg::Imu output = *msg;

        // 初始化角速度协方差
        output.angular_velocity_covariance.fill(0.0);

        output.angular_velocity_covariance[0] = 0.0001;
        output.angular_velocity_covariance[4] = 0.0001;
        output.angular_velocity_covariance[8] = 0.0001;

        imu_pub_->publish(output);

        RCLCPP_INFO_THROTTLE(
            get_logger(),
            *get_clock(),
            1000,
            "IMU Wz: %.4f rad/s",
            output.angular_velocity.z);
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    rclcpp::spin(
        std::make_shared<ImuFilterNode>());

    rclcpp::shutdown();

    return 0;
}
