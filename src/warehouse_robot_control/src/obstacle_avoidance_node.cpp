
#include <chrono>
#include <cmath>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"

using namespace std::chrono_literals;

class ObstacleAvoidanceNode : public rclcpp::Node
{
public:
    ObstacleAvoidanceNode() : Node("obstacle_avoidance_node")
    {
        // 订阅障碍物距离
        distance_sub_ =
            create_subscription<std_msgs::msg::Float32MultiArray>(
                "/obstacle_distances",
                10,
                [this](std_msgs::msg::Float32MultiArray::SharedPtr msg)
                {
                    distance_callback(msg);
                });

        // 发布机器人运动指令
        cmd_pub_ =
            create_publisher<geometry_msgs::msg::Twist>(
                "/cmd_vel", 10);

        // 10Hz 决策循环
        timer_ = create_wall_timer(
            100ms,
            [this]()
            {
                control_loop();
            });

        RCLCPP_INFO(get_logger(), "Obstacle avoidance started");
    }

private:
    enum class State
    {
        WAIT,
        FORWARD,
        TURN_LEFT,
        TURN_RIGHT,
        STOP
    };

    State state_ = State::WAIT;

    const double linear_speed_ = 0.15;
    const double angular_speed_ = 0.6;

    const double obstacle_distance_ = 0.55;
    const double clear_distance_ = 0.80;
    const double emergency_distance_ = 0.38;

    float front_ = 0.0f;
    float left_ = 0.0f;
    float right_ = 0.0f;
    float nearest_ = 0.0f;

    bool received_data_ = false;
    bool valid_data_ = false;
    bool turn_failed_ = false;

    std::chrono::steady_clock::time_point last_data_;
    std::chrono::steady_clock::time_point turn_start_;

    rclcpp::Subscription<
        std_msgs::msg::Float32MultiArray>::SharedPtr distance_sub_;

    rclcpp::Publisher<
        geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;

    rclcpp::TimerBase::SharedPtr timer_;

    bool valid_distance(float d)
    {
        return !std::isnan(d) && d >= 0.0f;
    }

    void distance_callback(
        const std_msgs::msg::Float32MultiArray::SharedPtr msg)
    {
        received_data_ = true;
        last_data_ = std::chrono::steady_clock::now();

        valid_data_ = false;

        if (msg->data.size() < 4)
            return;

        front_ = msg->data[0];
        left_ = msg->data[1];
        right_ = msg->data[2];
        nearest_ = msg->data[3];

        valid_data_ =
            valid_distance(front_) &&
            valid_distance(left_) &&
            valid_distance(right_) &&
            valid_distance(nearest_);
    }

    const char* state_name(State state)
    {
        switch (state)
        {
            case State::WAIT:       return "WAIT";
            case State::FORWARD:    return "FORWARD";
            case State::TURN_LEFT:  return "TURN_LEFT";
            case State::TURN_RIGHT: return "TURN_RIGHT";
            case State::STOP:       return "STOP";
        }

        return "UNKNOWN";
    }

    void change_state(State new_state)
    {
        if (state_ == new_state)
            return;

        RCLCPP_INFO(
            get_logger(),
            "%s -> %s",
            state_name(state_),
            state_name(new_state));

        state_ = new_state;

        if (state_ == State::TURN_LEFT ||
            state_ == State::TURN_RIGHT)
        {
            turn_start_ = std::chrono::steady_clock::now();
        }
    }

    void publish_velocity(double v, double w)
    {
        geometry_msgs::msg::Twist msg;

        msg.linear.x = v;
        msg.angular.z = w;

        cmd_pub_->publish(msg);
    }

    void control_loop()
    {
        auto now = std::chrono::steady_clock::now();

        // 1. 等待感知数据
        if (!received_data_)
        {
            change_state(State::WAIT);
            publish_velocity(0.0, 0.0);
            return;
        }

        // 2. 安全保护
        if (!valid_data_ ||
            now - last_data_ > 500ms ||
            nearest_ <= emergency_distance_ ||
            turn_failed_)
        {
            change_state(State::STOP);
            publish_velocity(0.0, 0.0);
            return;
        }

        // 3. 状态切换
        switch (state_)
        {
            case State::WAIT:
            case State::STOP:
            case State::FORWARD:
            {
                if (front_ <= obstacle_distance_)
                {
                    // 选择空间更大的方向
                    if (left_ >= right_)
                        change_state(State::TURN_LEFT);
                    else
                        change_state(State::TURN_RIGHT);
                }
                else
                {
                    change_state(State::FORWARD);
                }

                break;
            }

            case State::TURN_LEFT:
            case State::TURN_RIGHT:
            {
                // 转向期间保持方向
                if (front_ >= clear_distance_)
                {
                    change_state(State::FORWARD);
                }
                else if (now - turn_start_ > 6s)
                {
                    // 长时间无法脱困，停止运动
                    turn_failed_ = true;
                    change_state(State::STOP);
                }

                break;
            }
        }

        // 4. 根据当前状态执行动作
        switch (state_)
        {
            case State::FORWARD:
                publish_velocity(linear_speed_, 0.0);
                break;

            case State::TURN_LEFT:
                publish_velocity(0.0, angular_speed_);
                break;

            case State::TURN_RIGHT:
                publish_velocity(0.0, -angular_speed_);
                break;

            default:
                publish_velocity(0.0, 0.0);
                break;
        }
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ObstacleAvoidanceNode>());
    rclcpp::shutdown();
    return 0;
}
