
#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"

class LaserPerceptionNode : public rclcpp::Node
{
public:
    LaserPerceptionNode() : Node("laser_perception_node")
    {
        scan_sub_ =
            create_subscription<sensor_msgs::msg::LaserScan>(
                "/scan",
                rclcpp::SensorDataQoS(),
                [this](sensor_msgs::msg::LaserScan::SharedPtr msg)
                {
                    scan_callback(msg);
                });

        distance_pub_ =
            create_publisher<std_msgs::msg::Float32MultiArray>(
                "/obstacle_distances", 10);
    }

private:
    static constexpr double PI = 3.141592653589793;

    rclcpp::Subscription<
        sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;

    rclcpp::Publisher<
        std_msgs::msg::Float32MultiArray>::SharedPtr distance_pub_;

    struct Sector
    {
        float distance = std::numeric_limits<float>::infinity();
        bool valid = false;
        bool invalid = false;

        void update(float value)
        {
            if (std::isnan(value))
            {
                invalid = true;
                return;
            }

            valid = true;
            distance = std::min(distance, value);
        }

        float result() const
        {
            if (!valid || invalid)
                return std::numeric_limits<float>::quiet_NaN();

            return distance;
        }
    };

    void scan_callback(
        const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        Sector front, left, right, nearest;

        bool scan_valid =
            msg->ranges.size() > 1 &&
            std::isfinite(msg->angle_min) &&
            std::isfinite(msg->angle_increment) &&
            msg->angle_increment > 0.0 &&
            msg->angle_increment * (msg->ranges.size() - 1) > 6.0 &&
            std::isfinite(msg->range_min) &&
            std::isfinite(msg->range_max) &&
            msg->range_min > 0.0 &&
            msg->range_max > msg->range_min;

        if (scan_valid)
        {
            for (std::size_t i = 0; i < msg->ranges.size(); ++i)
            {
                float d = msg->ranges[i];

                if (d < msg->range_min)
                {
                    // 距离过近，保守处理
                    d = 0.0f;
                }
                else if (std::isfinite(d) && d > msg->range_max)
                {
                    d = std::numeric_limits<float>::quiet_NaN();
                }

                double degree =
                    (msg->angle_min +
                     i * msg->angle_increment) * 180.0 / PI;

                nearest.update(d);

                if (degree >= -45.0 && degree <= 45.0)
                    front.update(d);

                if (degree >= 45.0 && degree <= 135.0)
                    left.update(d);

                if (degree >= -135.0 && degree <= -45.0)
                    right.update(d);
            }
        }

        std_msgs::msg::Float32MultiArray distances;

        distances.data = {
            front.result(),
            left.result(),
            right.result(),
            nearest.result()
        };

        distance_pub_->publish(distances);

        RCLCPP_INFO_THROTTLE(
            get_logger(),
            *get_clock(),
            1000,
            "Front: %.2f | Left: %.2f | Right: %.2f | Nearest: %.2f",
            distances.data[0],
            distances.data[1],
            distances.data[2],
            distances.data[3]);
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LaserPerceptionNode>());
    rclcpp::shutdown();
    return 0;
}
