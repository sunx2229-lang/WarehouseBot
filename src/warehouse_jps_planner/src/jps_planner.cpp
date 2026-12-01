
#include <memory>
#include <string>
#include <cmath>
#include <mutex>
#include <optional>
#include <chrono>
#include <stdexcept>

#include "rclcpp/rclcpp.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"

#include "warehouse_jps_planner/straight_index.hpp"

namespace warehouse_jps_planner
{

class JpsPlanner : public nav2_core::GlobalPlanner
{
public:
    JpsPlanner() = default;

    void configure(
        const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent,
        std::string name,
        std::shared_ptr<tf2_ros::Buffer> /*tf*/,
        std::shared_ptr<nav2_costmap_2d::Costmap2DROS>
            costmap_ros
    ) override
    {
        auto node = parent.lock();

        if (!node)
            throw std::runtime_error("Invalid lifecycle node");

        clock_ = node->get_clock();
        name_ = name;

        costmap_ros_ = costmap_ros;
        costmap_ = costmap_ros_->getCostmap();

        global_frame_ = costmap_ros_->getGlobalFrameID();

        // 二值化障碍物阈值
        const std::string param = name_ + ".blocked_cost";

        if (!node->has_parameter(param))
        {
            node->declare_parameter<int>(param, 253);
        }

        auto threshold = node->get_parameter(param).as_int();

        if (threshold < 1 || threshold > 253)
        {
            throw std::runtime_error(
                "blocked_cost must be between 1 and 253");
        }

        blocked_cost_ = static_cast<int>(threshold);

        const auto index_param =
            name_ + ".use_direction_index";

        if (!node->has_parameter(index_param))
            node->declare_parameter<bool>(index_param, false);

        use_direction_index_ =
            node->get_parameter(index_param).as_bool();

        RCLCPP_INFO(
            logger_,
            "JPS configured: frame=%s blocked_cost=%d",
            global_frame_.c_str(),
            blocked_cost_);
    }

    void cleanup() override
    {
        std::lock_guard<std::mutex> lock(index_mutex_);

        index_.reset();
        costmap_ = nullptr;
        costmap_ros_.reset();
        clock_.reset();

        RCLCPP_INFO(logger_, "JPS cleaned up");
    }

    void activate() override
    {
        RCLCPP_INFO(logger_, "JPS activated");
    }

    void deactivate() override
    {
        RCLCPP_INFO(logger_, "JPS deactivated");
    }

    nav_msgs::msg::Path createPlan(
        const geometry_msgs::msg::PoseStamped& start,
        const geometry_msgs::msg::PoseStamped& goal
    ) override
    {
        using Clock = std::chrono::steady_clock;

        auto begin = Clock::now();

        nav_msgs::msg::Path path;

        path.header.frame_id = global_frame_;
        path.header.stamp = clock_->now();

        // 1. 检查坐标系
        if (start.header.frame_id != global_frame_ ||
            goal.header.frame_id != global_frame_)
        {
            RCLCPP_ERROR(logger_, "Invalid planning frame");
            return path;
        }

        // 检查坐标是否合法
        if (!std::isfinite(start.pose.position.x) ||
            !std::isfinite(start.pose.position.y) ||
            !std::isfinite(goal.pose.position.x) ||
            !std::isfinite(goal.pose.position.y))
        {
            RCLCPP_ERROR(logger_, "Invalid pose");
            return path;
        }

        unsigned int sx, sy, gx, gy;

        double resolution;
        double origin_x;
        double origin_y;

        std::optional<Grid> snapshot;

        // 2. 获取 Costmap 快照
        {
            std::lock_guard<
                nav2_costmap_2d::Costmap2D::mutex_t>
                lock(*costmap_->getMutex());

            // 实际坐标转换为栅格坐标
            if (!costmap_->worldToMap(
                    start.pose.position.x,
                    start.pose.position.y,
                    sx, sy) ||
                !costmap_->worldToMap(
                    goal.pose.position.x,
                    goal.pose.position.y,
                    gx, gy))
            {
                RCLCPP_WARN(
                    logger_, "Start or goal outside costmap");

                return path;
            }

            const int width =
                costmap_->getSizeInCellsX();

            const int height =
                costmap_->getSizeInCellsY();

            resolution = costmap_->getResolution();

            origin_x = costmap_->getOriginX();
            origin_y = costmap_->getOriginY();

            snapshot.emplace(width, height);

            // Costmap 转换为二值栅格地图
            for (int y = 0; y < height; ++y)
            {
                for (int x = 0; x < width; ++x)
                {
                    auto cost = costmap_->getCost(x, y);

                    bool blocked =
                        cost >= blocked_cost_;

                    snapshot->set_blocked(
                        {x, y}, blocked);
                }
            }

        } // 离开作用域后自动释放地图锁



        // 3. 构造 JPS 起点和终点
        Point s{
            static_cast<int>(sx),
            static_cast<int>(sy)
        };

        Point g{
            static_cast<int>(gx),
            static_cast<int>(gy)
        };

        if (!snapshot->walkable(s) ||
            !snapshot->walkable(g))
        {
            RCLCPP_WARN(
                logger_, "Start or goal is blocked");

            return path;
        }

        // 4. 调用自主开发的 JPS 算法
        std::unique_lock<std::mutex> lock(index_mutex_);

        auto index_begin = Clock::now();

        const char* index_mode = "DISABLED";

        if (use_direction_index_)
        {
            if (index_ &&
                index_->grid().same_cells(*snapshot))
            {
                index_mode = "REUSE";
            }
            else
            {
                index_ = std::make_unique<StraightIndex>(
                    *snapshot);

                index_mode = "REBUILD";
            }
        }

        double index_ms =
            std::chrono::duration<double, std::milli>(
                Clock::now() - index_begin).count();

        auto search_begin = Clock::now();

        SearchResult result = use_direction_index_
            ? jps_indexed(*index_, s, g)
            : jps(*snapshot, s, g);

        auto search_end = Clock::now();

        lock.unlock();

        RCLCPP_INFO(
            logger_,
            "JPS INDEX | mode=%s | index=%.4f ms",
            index_mode,
            index_ms);

        if (!result.success || result.path.empty())
        {
            RCLCPP_WARN(logger_, "JPS: no valid path");
            return path;
        }

        // 5. 再次检查路径合法性
        for (std::size_t i = 1;
             i < result.path.size(); ++i)
        {
            if (!snapshot->can_step(
                    result.path[i - 1],
                    result.path[i]))
            {
                RCLCPP_ERROR(
                    logger_, "JPS generated illegal step");

                return path;
            }
        }

        // 6. 栅格路径转换为 ROS2 路径
        for (Point p : result.path)
        {
            geometry_msgs::msg::PoseStamped pose;

            pose.header = path.header;

            // 转换为栅格中心的实际坐标
            pose.pose.position.x =
                origin_x + (p.x + 0.5) * resolution;

            pose.pose.position.y =
                origin_y + (p.y + 0.5) * resolution;

            pose.pose.position.z = 0.0;
            pose.pose.orientation.w = 1.0;

            path.poses.push_back(pose);
        }

        // 7. 保留真实起终点，而非栅格中心
        if (path.poses.size() == 1)
        {
            path.poses.front().pose = start.pose;

            double distance = std::hypot(
                goal.pose.position.x - start.pose.position.x,
                goal.pose.position.y - start.pose.position.y);

            if (distance > 1e-9)
                path.poses.push_back(path.poses.front());
        }
        else
        {
            path.poses.front().pose = start.pose;
        }

        path.poses.back().pose = goal.pose;

        // 8. 根据路径方向设置四元数
        for (std::size_t i = 0;
             i + 1 < path.poses.size(); ++i)
        {
            auto& current = path.poses[i].pose;
            const auto& next = path.poses[i + 1].pose;

            double yaw = std::atan2(
                next.position.y - current.position.y,
                next.position.x - current.position.x);

            current.orientation.x = 0.0;
            current.orientation.y = 0.0;
            current.orientation.z = std::sin(yaw / 2.0);
            current.orientation.w = std::cos(yaw / 2.0);
        }

        // 9. 记录规划性能
        double search_ms =
            std::chrono::duration<double, std::milli>(
                search_end - search_begin).count();

        double total_ms =
            std::chrono::duration<double, std::milli>(
                Clock::now() - begin).count();

        double length_m = 0.0;

        for (std::size_t i = 1;
             i < path.poses.size(); ++i)
        {
            const auto& a =
                path.poses[i - 1].pose.position;

            const auto& b =
                path.poses[i].pose.position;

            length_m += std::hypot(
                b.x - a.x, b.y - a.y);
        }

        RCLCPP_INFO(
            logger_,
            "JPS SUCCESS | points=%zu | expanded=%zu | "
            "length=%.3f m | search=%.3f ms | total=%.3f ms",
            path.poses.size(),
            result.expanded,
            length_m,
            search_ms,
            total_ms);

        return path;
    }

private:
    std::string name_;
    std::string global_frame_;

    rclcpp::Clock::SharedPtr clock_;

    std::shared_ptr<nav2_costmap_2d::Costmap2DROS>
        costmap_ros_;

    nav2_costmap_2d::Costmap2D* costmap_ = nullptr;

    int blocked_cost_ = 253;

    bool use_direction_index_ = false;

    std::mutex index_mutex_;

    std::unique_ptr<StraightIndex> index_;

    rclcpp::Logger logger_ =
        rclcpp::get_logger("warehouse_jps_planner");
};

}

PLUGINLIB_EXPORT_CLASS(
    warehouse_jps_planner::JpsPlanner,
    nav2_core::GlobalPlanner
)
