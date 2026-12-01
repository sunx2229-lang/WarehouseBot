
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <std_msgs/msg/string.hpp>

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <sstream>
#include <queue>
#include <cstdint>
#include <std_msgs/msg/int32.hpp>

#include "warehouse_robot_tasks/station_manager.hpp"

using namespace std::chrono_literals;

using NavigateToPose =
    nav2_msgs::action::NavigateToPose;

using GoalHandle =
    rclcpp_action::ClientGoalHandle<NavigateToPose>;

using NavClient =
    rclcpp_action::Client<NavigateToPose>;

using Clock = std::chrono::steady_clock;

// 定义配送任务状态
enum class State
{
    IDLE,
    GO_PICKUP,
    LOADING,
    GO_DROPOFF,
    UNLOADING,
    RETURN_HOME,
    COMPLETED,
    FAILED
};

struct Task
{
    std::uint64_t id;
    std::string pickup;
    std::string dropoff;
};

class DeliveryFSM
{
public:
    explicit DeliveryFSM(
        const rclcpp::Node::SharedPtr& node)
        : node_(node), stations_(node)
    {
        loading_time_ =
            node_->declare_parameter<double>(
                "loading_time", 3.0);

        unloading_time_ =
            node_->declare_parameter<double>(
                "unloading_time", 3.0);

        return_home_ =
            node_->declare_parameter<bool>(
                "return_home", true);

        if (!std::isfinite(loading_time_) ||
            !std::isfinite(unloading_time_) ||
            loading_time_ < 0.0 ||
            unloading_time_ < 0.0 ||
            (return_home_ && !stations_.exists("home")))
        {
            throw std::runtime_error("Invalid FSM parameters");
        }

        // 创建导航 Action Client
        client_ =
            rclcpp_action::create_client<NavigateToPose>(
                node_, "/navigate_to_pose");

        // 发布当前状态
        state_pub_ =
            node_->create_publisher<std_msgs::msg::String>(
                "/delivery/state",
                rclcpp::QoS(1).transient_local().reliable());

        max_pending_ =
            node_->declare_parameter<std::int64_t>(
                "max_pending", 10);

        if (max_pending_ < 1 || max_pending_ > 1000)
            throw std::runtime_error("Invalid queue capacity");

        queue_pub_ =
            node_->create_publisher<std_msgs::msg::Int32>(
                "/delivery/queue_size",
                rclcpp::QoS(1).transient_local().reliable());

        // 接收配送任务
        task_sub_ =
            node_->create_subscription<std_msgs::msg::String>(
                "/delivery/task",
                10,
                [this](std_msgs::msg::String::SharedPtr msg)
                {
                    receive_task(msg->data);
                });

        // 10 Hz 状态机定时器
        timer_ = node_->create_wall_timer(
            100ms,
            [this]()
            {
                update();
            });

        transition(State::IDLE);
        publish_queue_size();
    }

private:

    // 状态转换为字符串
    const char* state_name(State state) const
    {
        switch (state)
        {
            case State::IDLE:        return "IDLE";
            case State::GO_PICKUP:   return "GO_PICKUP";
            case State::LOADING:     return "LOADING";
            case State::GO_DROPOFF:  return "GO_DROPOFF";
            case State::UNLOADING:   return "UNLOADING";
            case State::RETURN_HOME: return "RETURN_HOME";
            case State::COMPLETED:   return "COMPLETED";
            case State::FAILED:      return "FAILED";
        }

        return "UNKNOWN";
    }

    // 切换并发布状态
    void transition(State next)
    {
        state_ = next;

        std_msgs::msg::String msg;
        msg.data = state_name(state_);

        state_pub_->publish(msg);

        RCLCPP_INFO(
            node_->get_logger(),
            "STATE: %s", msg.data.c_str());
    }

    // 任务失败处理
    void fail(const std::string& reason)
    {
        RCLCPP_ERROR(
            node_->get_logger(),
            "Delivery failed: %s", reason.c_str());

        RCLCPP_ERROR_STREAM(
            node_->get_logger(),
            "FAILED #" << current_task_id_
            << " | queue paused"
            << " | pending=" << pending_.size());

        transition(State::FAILED);
    }

    // 接收配送任务
    void publish_queue_size()
    {
        std_msgs::msg::Int32 msg;

        msg.data = static_cast<std::int32_t>(
            pending_.size());

        queue_pub_->publish(msg);
    }

    // 接收新订单
    void receive_task(const std::string& task)
    {
        if (state_ == State::FAILED)
        {
            RCLCPP_WARN(
                node_->get_logger(),
                "Task rejected: system is FAILED");
            return;
        }

        std::istringstream stream(task);
        std::string pickup, dropoff, extra;

        if (!(stream >> pickup >> dropoff) ||
            (stream >> extra))
        {
            RCLCPP_WARN(
                node_->get_logger(),
                "Invalid task format");
            return;
        }

        if (!stations_.exists(pickup) ||
            !stations_.exists(dropoff))
        {
            RCLCPP_WARN(
                node_->get_logger(),
                "Unknown station");
            return;
        }

        if (pending_.size() >=
            static_cast<std::size_t>(max_pending_))
        {
            RCLCPP_WARN(
                node_->get_logger(),
                "Task rejected: queue is full");
            return;
        }

        Task order{
            next_task_id_++,
            pickup,
            dropoff
        };

        pending_.push(order);

        publish_queue_size();

        RCLCPP_INFO_STREAM(
            node_->get_logger(),
            "QUEUED #" << order.id
            << " | " << pickup << " -> " << dropoff
            << " | pending=" << pending_.size());
    }

    // 自动执行队首订单
    void dispatch_next()
    {
        if (state_ != State::IDLE ||
            pending_.empty() ||
            !client_->action_server_is_ready())
        {
            return;
        }

        Task order = pending_.front();
        pending_.pop();

        current_task_id_ = order.id;
        pickup_ = order.pickup;
        dropoff_ = order.dropoff;

        publish_queue_size();

        RCLCPP_INFO_STREAM(
            node_->get_logger(),
            "START #" << current_task_id_
            << " | " << pickup_ << " -> " << dropoff_);

        start_navigation(
            pickup_, State::GO_PICKUP);
    }

    // 非阻塞导航
    void start_navigation(
        const std::string& station,
        State next_state)
    {
        const auto& target = stations_.get(station);

        NavigateToPose::Goal goal;

        goal.pose.header.frame_id = "map";
        goal.pose.header.stamp = node_->now();

        goal.pose.pose.position.x = target[0];
        goal.pose.pose.position.y = target[1];

        goal.pose.pose.orientation.z =
            std::sin(target[2] / 2.0);

        goal.pose.pose.orientation.w =
            std::cos(target[2] / 2.0);

        NavClient::SendGoalOptions options;

        // 目标是否被接受
        options.goal_response_callback =
            [this](GoalHandle::SharedPtr handle)
            {
                if (!handle)
                {
                    fail("Navigation goal rejected");
                    return;
                }

                active_goal_ = handle;
            };

        // 导航实时反馈
        options.feedback_callback =
            [this](
                GoalHandle::SharedPtr,
                const std::shared_ptr<
                    const NavigateToPose::Feedback> feedback)
            {
                RCLCPP_INFO_THROTTLE(
                    node_->get_logger(),
                    *node_->get_clock(),
                    2000,
                    "Remaining distance: %.2f m",
                    feedback->distance_remaining);
            };

        // 导航最终结果
        options.result_callback =
            [this, next_state](
                const GoalHandle::WrappedResult& result)
            {
                active_goal_.reset();

                if (state_ != next_state)
                    return;

                if (result.code !=
                    rclcpp_action::ResultCode::SUCCEEDED)
                {
                    fail("Navigation unsuccessful");
                    return;
                }

                navigation_succeeded();
            };

        transition(next_state);

        RCLCPP_INFO(
            node_->get_logger(),
            "Navigating to %s", station.c_str());

        try
        {
            client_->async_send_goal(goal, options);
        }
        catch (const std::exception& e)
        {
            fail(e.what());
        }
    }

    // 设置装卸货计时
    void set_deadline(double seconds)
    {
        deadline_ = Clock::now() +
            std::chrono::duration_cast<Clock::duration>(
                std::chrono::duration<double>(seconds));
    }

    // 导航成功后切换状态
    void navigation_succeeded()
    {
        switch (state_)
        {
            case State::GO_PICKUP:

                transition(State::LOADING);
                set_deadline(loading_time_);

                break;

            case State::GO_DROPOFF:

                transition(State::UNLOADING);
                set_deadline(unloading_time_);

                break;

            case State::RETURN_HOME:

                complete();
                break;

            default:
                break;
        }
    }

    // 完成任务
    void complete()
    {
        transition(State::COMPLETED);

        RCLCPP_INFO_STREAM(
            node_->get_logger(),
            "FINISHED #" << current_task_id_
            << " | pending=" << pending_.size());

        RCLCPP_INFO(
            node_->get_logger(),
            "DELIVERY COMPLETED: %s -> %s",
            pickup_.c_str(),
            dropoff_.c_str());

        set_deadline(1.0);
    }

    // 定时更新状态机
    void update()
    {
        switch (state_)
        {
            case State::IDLE:

                dispatch_next();
                break;

            case State::LOADING:

                if (Clock::now() >= deadline_)
                {
                    start_navigation(
                        dropoff_,
                        State::GO_DROPOFF);
                }

                break;

            case State::UNLOADING:

                if (Clock::now() >= deadline_)
                {
                    if (return_home_)
                    {
                        start_navigation(
                            "home",
                            State::RETURN_HOME);
                    }
                    else
                    {
                        complete();
                    }
                }

                break;

            case State::COMPLETED:

                if (Clock::now() >= deadline_)
                {
                    transition(State::IDLE);
                }

                break;

            default:
                break;
        }
    }

private:

    rclcpp::Node::SharedPtr node_;

    StationManager stations_;

    NavClient::SharedPtr client_;

    GoalHandle::SharedPtr active_goal_;

    rclcpp::Publisher<
        std_msgs::msg::String>::SharedPtr state_pub_;

    rclcpp::Subscription<
        std_msgs::msg::String>::SharedPtr task_sub_;

    rclcpp::TimerBase::SharedPtr timer_;

    std::queue<Task> pending_;

    std::uint64_t next_task_id_ = 1;
    std::uint64_t current_task_id_ = 0;

    std::int64_t max_pending_ = 10;

    rclcpp::Publisher<
        std_msgs::msg::Int32>::SharedPtr queue_pub_;

    State state_ = State::IDLE;

    std::string pickup_;
    std::string dropoff_;

    double loading_time_ = 3.0;
    double unloading_time_ = 3.0;

    bool return_home_ = true;

    Clock::time_point deadline_{};
};


int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    auto node =
        std::make_shared<rclcpp::Node>("delivery_queue");

    try
    {
        DeliveryFSM fsm(node);

        rclcpp::spin(node);
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(
            node->get_logger(), "%s", e.what());

        rclcpp::shutdown();

        return 1;
    }

    if (rclcpp::ok())
        rclcpp::shutdown();

    return 0;
}
