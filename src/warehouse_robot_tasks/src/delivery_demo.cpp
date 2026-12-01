
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>
#include <thread>

using namespace std::chrono_literals;

using NavigateToPose =
    nav2_msgs::action::NavigateToPose;

using GoalHandle =
    rclcpp_action::ClientGoalHandle<NavigateToPose>;

using NavClient =
    rclcpp_action::Client<NavigateToPose>;

// 执行一次导航任务
bool navigate(
    const rclcpp::Node::SharedPtr& node,
    const NavClient::SharedPtr& client,
    const std::string& name,
    const std::vector<double>& target)
{
    NavigateToPose::Goal goal;

    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = node->now();

    goal.pose.pose.position.x = target[0];
    goal.pose.pose.position.y = target[1];

    double yaw = target[2];

    goal.pose.pose.orientation.z =
        std::sin(yaw / 2.0);

    goal.pose.pose.orientation.w =
        std::cos(yaw / 2.0);

    RCLCPP_INFO(
        node->get_logger(),
        "Navigating to %s: (%.2f, %.2f)",
        name.c_str(), target[0], target[1]);

    // 设置反馈回调
    NavClient::SendGoalOptions options;

    options.feedback_callback =
        [node](
            GoalHandle::SharedPtr,
            const std::shared_ptr<
                const NavigateToPose::Feedback> feedback)
        {
            RCLCPP_INFO_THROTTLE(
                node->get_logger(),
                *node->get_clock(),
                2000,
                "Remaining distance: %.2f m",
                feedback->distance_remaining);
        };

    // 发送导航目标
    auto goal_future =
        client->async_send_goal(goal, options);

    if (rclcpp::spin_until_future_complete(
            node, goal_future) !=
        rclcpp::FutureReturnCode::SUCCESS)
    {
        return false;
    }

    auto handle = goal_future.get();

    if (!handle)
    {
        RCLCPP_ERROR(
            node->get_logger(), "Goal rejected");

        return false;
    }

    // 等待导航完成
    auto result_future =
        client->async_get_result(handle);

    if (rclcpp::spin_until_future_complete(
            node, result_future) !=
        rclcpp::FutureReturnCode::SUCCESS)
    {
        return false;
    }

    auto result = result_future.get();

    if (result.code ==
        rclcpp_action::ResultCode::SUCCEEDED)
    {
        RCLCPP_INFO(
            node->get_logger(),
            "Arrived at %s", name.c_str());

        return true;
    }

    RCLCPP_ERROR(
        node->get_logger(),
        "Navigation failed: %s", name.c_str());

    return false;
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    auto node =
        std::make_shared<rclcpp::Node>(
            "delivery_demo");

    auto pickup =
        node->declare_parameter<std::vector<double>>(
            "pickup", std::vector<double>{});

    auto dropoff =
        node->declare_parameter<std::vector<double>>(
            "dropoff", std::vector<double>{});
    // 检查目标参数
    auto valid = [](const std::vector<double>& p)
    {
        return p.size() == 3 &&
               std::isfinite(p[0]) &&
               std::isfinite(p[1]) &&
               std::isfinite(p[2]);
    };

    if (!valid(pickup) || !valid(dropoff))
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Invalid pickup/dropoff parameters");

        rclcpp::shutdown();
        return 1;
    }

    auto client =
        rclcpp_action::create_client<NavigateToPose>(
            node, "/navigate_to_pose");

    // 等待 Nav2 服务端
    if (!client->wait_for_action_server(10s))
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Nav2 action server unavailable");

        rclcpp::shutdown();
        return 1;
    }

    RCLCPP_INFO(
        node->get_logger(), "Delivery task started");

    // 第一阶段：前往取货点
    if (!navigate(node, client, "PICKUP", pickup))
    {
        rclcpp::shutdown();
        return 1;
    }

    // 第二阶段：模拟装货
    RCLCPP_INFO(node->get_logger(), "Loading...");
    std::this_thread::sleep_for(3s);

    // 第三阶段：前往送货点
    if (!navigate(node, client, "DROPOFF", dropoff))
    {
        rclcpp::shutdown();
        return 1;
    }

    // 第四阶段：模拟卸货
    RCLCPP_INFO(node->get_logger(), "Unloading...");
    std::this_thread::sleep_for(3s);

    RCLCPP_INFO(
        node->get_logger(), "DELIVERY COMPLETED");

    rclcpp::shutdown();

    return 0;
}
