#include "warehouse_robot_tasks/station_manager.hpp"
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

    auto node = std::make_shared<rclcpp::Node>(
        "delivery_station_demo");

    try
    {
        // 加载仓库站点
        StationManager stations(node);

        auto pickup =
            node->declare_parameter<std::string>(
                "pickup_station", "pickup_a");

        auto dropoff =
            node->declare_parameter<std::string>(
                "dropoff_station", "dropoff_b");

        double loading_time =
            node->declare_parameter<double>(
                "loading_time", 3.0);

        double unloading_time =
            node->declare_parameter<double>(
                "unloading_time", 3.0);

        bool return_home =
            node->declare_parameter<bool>(
                "return_home", true);

        // 检查参数
        if (!stations.exists(pickup) ||
            !stations.exists(dropoff) ||
            (return_home && !stations.exists("home")))
        {
            throw std::runtime_error(
                "Unknown station name");
        }

        if (!std::isfinite(loading_time) ||
            !std::isfinite(unloading_time) ||
            loading_time < 0.0 ||
            unloading_time < 0.0)
        {
            throw std::runtime_error(
                "Invalid loading time");
        }

        // 创建 Action Client
        auto client =
            rclcpp_action::create_client<NavigateToPose>(
                node, "/navigate_to_pose");

        if (!client->wait_for_action_server(10s))
        {
            throw std::runtime_error(
                "Nav2 action server unavailable");
        }

        RCLCPP_INFO(
            node->get_logger(),
            "Delivery: %s -> %s",
            pickup.c_str(), dropoff.c_str());

        // 1. 前往取货站点
        if (!navigate(
                node, client,
                pickup, stations.get(pickup)))
        {
            throw std::runtime_error(
                "Pickup navigation failed");
        }

        // 2. 模拟装货
        RCLCPP_INFO(node->get_logger(), "Loading...");

        std::this_thread::sleep_for(
            std::chrono::duration<double>(loading_time));

        // 3. 前往送货站点
        if (!navigate(
                node, client,
                dropoff, stations.get(dropoff)))
        {
            throw std::runtime_error(
                "Dropoff navigation failed");
        }

        // 4. 模拟卸货
        RCLCPP_INFO(node->get_logger(), "Unloading...");

        std::this_thread::sleep_for(
            std::chrono::duration<double>(unloading_time));

        // 5. 自动返回停车区
        if (return_home)
        {
            RCLCPP_INFO(
                node->get_logger(), "Returning home...");

            if (!navigate(
                    node, client,
                    "home", stations.get("home")))
            {
                throw std::runtime_error(
                    "Return home failed");
            }
        }

        RCLCPP_INFO(
            node->get_logger(),
            "DELIVERY COMPLETED");

        rclcpp::shutdown();
        return 0;
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(
            node->get_logger(), "%s", e.what());

        rclcpp::shutdown();
        return 1;
    }
}

