
#include <chrono>
#include <iostream>
#include <termios.h>
#include <unistd.h>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"

using namespace std::chrono_literals;

// 终端键盘模式管理
class TerminalMode
{
private:
    termios old_settings_{};
    bool enabled_ = false;

public:
    TerminalMode()
    {
        if (tcgetattr(STDIN_FILENO, &old_settings_) != 0)
            return;

        termios settings = old_settings_;

        settings.c_lflag &= ~(ICANON | ECHO);
        settings.c_cc[VMIN] = 0;
        settings.c_cc[VTIME] = 0;

        enabled_ =
            tcsetattr(STDIN_FILENO, TCSANOW, &settings) == 0;
    }

    bool enabled() const
    {
        return enabled_;
    }

    ~TerminalMode()
    {
        if (enabled_)
            tcsetattr(STDIN_FILENO, TCSANOW, &old_settings_);
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<rclcpp::Node>(
        "keyboard_teleop_node");

    auto publisher =
        node->create_publisher<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10);

    TerminalMode terminal;

    if (!terminal.enabled())
    {
        std::cerr << "Terminal initialization failed\n";
        rclcpp::shutdown();
        return 1;
    }

    const double linear_speed = 0.2;
    const double angular_speed = 1.0;

    double v = 0.0;
    double w = 0.0;

    auto last_key = std::chrono::steady_clock::now();

    std::cout << "\n===== WarehouseBot Teleop =====\n"
              << "w: Forward\n"
              << "s: Backward\n"
              << "a: Turn left\n"
              << "d: Turn right\n"
              << "Space: Stop\n"
              << "q: Quit\n";

    rclcpp::WallRate rate(10.0);

    bool running = true;

    while (rclcpp::ok() && running)
    {
        char keys[64];

        ssize_t count = read(
            STDIN_FILENO, keys, sizeof(keys));

        for (ssize_t i = 0; i < count; ++i)
        {
            bool valid = true;

            switch (keys[i])
            {
                case 'w':
                    v = linear_speed;
                    w = 0.0;
                    break;

                case 's':
                    v = -linear_speed;
                    w = 0.0;
                    break;

                case 'a':
                    v = 0.0;
                    w = angular_speed;
                    break;

                case 'd':
                    v = 0.0;
                    w = -angular_speed;
                    break;

                case ' ':
                    v = 0.0;
                    w = 0.0;
                    break;

                case 'q':
                    v = 0.0;
                    w = 0.0;
                    running = false;
                    break;

                default:
                    valid = false;
                    break;
            }

            if (valid)
                last_key = std::chrono::steady_clock::now();

            if (!running)
                break;
        }

        // 长时间未收到按键，自动停车
        if (std::chrono::steady_clock::now() - last_key > 650ms)
        {
            v = 0.0;
            w = 0.0;
        }

        geometry_msgs::msg::Twist msg;

        msg.linear.x = v;
        msg.angular.z = w;

        publisher->publish(msg);

        rate.sleep();
    }

    rclcpp::shutdown();

    return 0;
}
