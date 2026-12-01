
from pathlib import Path
import yaml

root = Path(__file__).resolve().parent.parent

s = (root / "src/delivery_queue.cpp").read_text()


def replace(old, new):
    global s

    assert s.count(old) == 1, f"Pattern mismatch: {old}"

    s = s.replace(old, new)


# 1. 新增头文件
replace(
    '#include <queue>',
    '''#include <queue>
#include <std_msgs/msg/empty.hpp>'''
)

# 2. 新增状态
replace(
    '    FAILED\n};',
    '''    FAILED,
    CANCELING,
    CANCELED
};'''
)

replace(
    '            case State::FAILED:      return "FAILED";',
    '''            case State::FAILED:      return "FAILED";
            case State::CANCELING:   return "CANCELING";
            case State::CANCELED:    return "CANCELED";'''
)

# 3. 增加取消和恢复接口
replace(
    '        // 10 Hz 状态机定时器',
    '''        navigation_timeout_ =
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

        // 10 Hz 状态机定时器'''
)

# 4. 暂停状态下拒绝新订单
replace(
    '        if (state_ == State::FAILED)',
    '''        if (state_ == State::FAILED ||
            state_ == State::CANCELED ||
            state_ == State::CANCELING)'''
)

# 5. 增加取消处理与故障恢复
replace(
    '    // 非阻塞导航',
    '''    bool is_navigating() const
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

    // 非阻塞导航'''
)

# 6. 修改目标响应回调
replace(
    '''                if (!handle)
                {
                    fail("Navigation goal rejected");
                    return;
                }

                active_goal_ = handle;''',
    '''                if (!handle)
                {
                    nav_pending_ = false;

                    if (state_ == State::CANCELING)
                        finish_cancel();
                    else
                        fail("Navigation goal rejected");

                    return;
                }

                active_goal_ = handle;'''
)

# 7. 修改导航结果回调
replace(
    '''                active_goal_.reset();

                if (state_ != next_state)
                    return;''',
    '''                const bool terminal =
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
                    return;'''
)

# 8. 设置导航超时
replace(
    '        transition(next_state);',
    '''        nav_pending_ = true;

        cancel_sent_ = false;

        timeout_cancel_ = false;

        navigation_deadline_ = Clock::now() +
            std::chrono::duration_cast<Clock::duration>(
                std::chrono::duration<double>(
                    navigation_timeout_));

        transition(next_state);'''
)

# 9. 发送目标异常时禁止继续调度
replace(
    '            fail(e.what());',
    '''            RCLCPP_ERROR(
                node_->get_logger(),
                "Goal request error: %s", e.what());

            request_cancel(true);'''
)

# 10. 定时检测导航超时
replace(
    '''    void update()
    {
        switch (state_)''',
    '''    void update()
    {
        if (is_navigating() &&
            Clock::now() >= navigation_deadline_)
        {
            RCLCPP_ERROR(
                node_->get_logger(),
                "NAVIGATION TIMEOUT");

            request_cancel(true);
        }

        switch (state_)'''
)

replace(
    '''                dispatch_next();
                break;''',
    '''                dispatch_next();
                break;

            case State::CANCELING:

                process_cancel();
                break;'''
)

# 11. 新增成员变量
replace(
    '    State state_ = State::IDLE;',
    '''    double navigation_timeout_ = 120.0;

    bool nav_pending_ = false;
    bool cancel_sent_ = false;
    bool timeout_cancel_ = false;

    Clock::time_point navigation_deadline_{};
    Clock::time_point cancel_deadline_{};

    rclcpp::Subscription<
        std_msgs::msg::Empty>::SharedPtr cancel_sub_;

    rclcpp::Subscription<
        std_msgs::msg::Empty>::SharedPtr reset_sub_;

    State state_ = State::IDLE;'''
)

replace(
    '("delivery_queue")',
    '("delivery_manager")'
)

# 12. 修改 CMake
cmake = (root / "CMakeLists.txt").read_text()

assert "add_executable(delivery_manager" not in cmake

anchor = "install(\n    TARGETS\n"

assert cmake.count(anchor) == 1

cmake = cmake.replace(
    anchor,
    '''add_executable(delivery_manager
    src/delivery_manager.cpp
)

target_include_directories(delivery_manager
    PRIVATE include
)

ament_target_dependencies(delivery_manager
    rclcpp
    rclcpp_action
    nav2_msgs
    geometry_msgs
    std_msgs
)

install(
    TARGETS
        delivery_manager
'''
)

# 13. 创建配置文件
config = yaml.safe_load(
    (root / "config/queue.yaml").read_text()
)

params = config["delivery_queue"]["ros__parameters"]

params["navigation_timeout"] = 120.0

new_config = {
    "delivery_manager": {
        "ros__parameters": params
    }
}

(root / "src/delivery_manager.cpp").write_text(s)

(root / "CMakeLists.txt").write_text(cmake)

(root / "config/manager.yaml").write_text(
    yaml.safe_dump(new_config, sort_keys=False)
)

print("PASS: delivery_manager.cpp")
print("PASS: CMakeLists.txt")
print("PASS: manager.yaml")
