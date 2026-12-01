
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_navfn_planner/navfn_planner.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace warehouse_jps_planner
{

class JpsPlanner : public nav2_core::GlobalPlanner
{
public:
    JpsPlanner() = default;

    // 初始化
    void configure(
        const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
        std::string name,
        std::shared_ptr<tf2_ros::Buffer> tf,
        std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros
    ) override
    {
        baseline_.configure(
            parent, name, tf, costmap_ros);

        RCLCPP_INFO(
            logger_,
            "JpsPlanner configured in baseline mode");
    }

    // 清理资源
    void cleanup() override
    {
        baseline_.cleanup();

        RCLCPP_INFO(logger_, "JpsPlanner cleaned up");
    }

    // 激活插件
    void activate() override
    {
        baseline_.activate();

        RCLCPP_INFO(logger_, "JpsPlanner activated");
    }

    // 停用插件
    void deactivate() override
    {
        baseline_.deactivate();

        RCLCPP_INFO(logger_, "JpsPlanner deactivated");
    }

    // 路径规划入口
    nav_msgs::msg::Path createPlan(
        const geometry_msgs::msg::PoseStamped & start,
        const geometry_msgs::msg::PoseStamped & goal
    ) override
    {
        RCLCPP_INFO(
            logger_,
            "Planning: (%.2f, %.2f) -> (%.2f, %.2f)",
            start.pose.position.x,
            start.pose.position.y,
            goal.pose.position.x,
            goal.pose.position.y);

        // 本阶段暂时调用原有 NavFn 规划器
        auto path = baseline_.createPlan(start, goal);

        RCLCPP_INFO(
            logger_,
            "Path generated: %zu poses",
            path.poses.size());

        return path;
    }

private:
    nav2_navfn_planner::NavfnPlanner baseline_;

    rclcpp::Logger logger_ =
        rclcpp::get_logger("warehouse_jps_planner");
};

}  // namespace warehouse_jps_planner

// 将 C++ 类注册为 Nav2 插件
PLUGINLIB_EXPORT_CLASS(
    warehouse_jps_planner::JpsPlanner,
    nav2_core::GlobalPlanner
)
