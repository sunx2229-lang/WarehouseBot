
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
#include <std_msgs/msg/empty.hpp>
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
    FAILED,
    CANCELING,
    CANCELED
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

        navigation_timeout_ =
            node_->declare_parameter<double>(
                "navigation_timeout", 120.0);

        if (!std::isfinite(navigation_timeout_) ||
            navigation_timeout_ <= 0.0 ||
            navigation_timeout_ > 3600.0)
        {
            throw std::runtime_error(
                "Invalid navigation timeout");
        }

        cancel_sub_ =
            node_->create_subscription<std_msgs::msg::Empty>(
                "/delivery/cancel", 10,
                [this](std_msgs::msg::Empty::SharedPtr)
                {
                    request_cancel(false);
                });

        reset_sub_ =
            node_->create_subscription<std_msgs::msg::Empty>(
                "/delivery/reset", 10,
                [this](std_msgs::msg::Empty::SharedPtr)
                {
                    reset();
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
            case State::CANCELING:   return "CANCELING";
            case State::CANCELED:    return "CANCELED";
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
        if (state_ == State::FAILED ||
            state_ == State::CANCELED ||
            state_ == State::CANCELING)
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

    bool is_navigating() const
    {
        return state_ == State::GO_PICKUP ||
               state_ == State::GO_DROPOFF ||
               state_ == State::RETURN_HOME;
    }

    // 确认导航已经结束后才能进入暂停状态
    void finish_cancel()
    {
        if (nav_pending_)
            return;

        if (timeout_cancel_)
        {
            fail("Navigation timeout");
        }
        else
        {
            RCLCPP_WARN_STREAM(
                node_->get_logger(),
                "CANCELED #" << current_task_id_
                << " | pending=" << pending_.size());

            transition(State::CANCELED);
        }
    }

    // 取消当前任务
    void request_cancel(bool timeout)
    {
        if (!is_navigating() &&
            state_ != State::LOADING &&
            state_ != State::UNLOADING)
        {
            return;
        }

        timeout_cancel_ = timeout;

        cancel_sent_ = false;

        transition(State::CANCELING);

        cancel_deadline_ = Clock::now() + 10s;

        if (!nav_pending_)
            finish_cancel();
    }

    // 发送 Action 取消请求
    void process_cancel()
    {
        if (!nav_pending_)
        {
            finish_cancel();
            return;
        }

        // 等待目标句柄，避免遗漏延迟到达的目标
        if (active_goal_ && !cancel_sent_)
        {
            cancel_sent_ = true;

            try
            {
                client_->async_cancel_goal(active_goal_);

                RCLCPP_WARN(
                    node_->get_logger(),
                    "Navigation cancel requested");
            }
            catch (const std::exception& e)
            {
                RCLCPP_ERROR(
                    node_->get_logger(),
                    "Cancel request error: %s", e.what());
            }
        }

        // 未收到终止确认时，保持暂停
        if (Clock::now() >= cancel_deadline_)
        {
            RCLCPP_ERROR(
                node_->get_logger(),
                "Waiting for navigation termination. "
                "Queue remains locked.");

            cancel_deadline_ = Clock::now() + 10s;
        }
    }

    // 人工确认后恢复调度
    void reset()
    {
        if (nav_pending_ || active_goal_)
        {
            RCLCPP_WARN(
                node_->get_logger(),
                "Reset rejected: navigation unresolved");

            return;
        }

        if (state_ != State::FAILED &&
            state_ != State::CANCELED)
        {
            RCLCPP_WARN(
                node_->get_logger(),
                "Reset rejected: invalid state");

            return;
        }

        if (!client_->action_server_is_ready())
        {
            RCLCPP_WARN(
                node_->get_logger(),
                "Reset rejected: Nav2 unavailable");

            return;
        }

        current_task_id_ = 0;

        timeout_cancel_ = false;
        cancel_sent_ = false;

        RCLCPP_INFO(
            node_->get_logger(),
            "RESET: resuming pending tasks");

        transition(State::IDLE);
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
                    nav_pending_ = false;

                    if (state_ == State::CANCELING)
                        finish_cancel();
                    else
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
                const bool terminal =
                    result.code ==
                        rclcpp_action::ResultCode::SUCCEEDED ||
                    result.code ==
                        rclcpp_action::ResultCode::ABORTED ||
                    result.code ==
                        rclcpp_action::ResultCode::CANCELED;

                if (!terminal)
                {
                    RCLCPP_ERROR(
                        node_->get_logger(),
                        "Unknown navigation result");

                    if (is_navigating())
                        request_cancel(true);

                    return;
                }

                active_goal_.reset();

                nav_pending_ = false;

                if (state_ == State::CANCELING)
                {
                    finish_cancel();
                    return;
                }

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

        nav_pending_ = true;

        cancel_sent_ = false;

        timeout_cancel_ = false;

        navigation_deadline_ = Clock::now() +
            std::chrono::duration_cast<Clock::duration>(
                std::chrono::duration<double>(
                    navigation_timeout_));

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
            RCLCPP_ERROR(
                node_->get_logger(),
                "Goal request error: %s", e.what());

            request_cancel(true);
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
        if (is_navigating() &&
            Clock::now() >= navigation_deadline_)
        {
            RCLCPP_ERROR(
                node_->get_logger(),
                "NAVIGATION TIMEOUT");

            request_cancel(true);
        }

        switch (state_)
        {
            case State::IDLE:

                dispatch_next();
                break;

            case State::CANCELING:

                process_cancel();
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

    double navigation_timeout_ = 120.0;

    bool nav_pending_ = false;
    bool cancel_sent_ = false;
    bool timeout_cancel_ = false;

    Clock::time_point navigation_deadline_{};
    Clock::time_point cancel_deadline_{};

    rclcpp::Subscription<
        std_msgs::msg::Empty>::SharedPtr cancel_sub_;

    rclcpp::Subscription<
        std_msgs::msg::Empty>::SharedPtr reset_sub_;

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
        std::make_shared<rclcpp::Node>("delivery_manager");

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
