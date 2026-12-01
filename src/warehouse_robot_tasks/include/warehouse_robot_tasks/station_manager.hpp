
#pragma once

#include <rclcpp/rclcpp.hpp>

#include <map>
#include <vector>
#include <string>
#include <cmath>
#include <stdexcept>

class StationManager
{
public:
    explicit StationManager(
        const rclcpp::Node::SharedPtr& node)
    {
        auto names =
            node->declare_parameter<std::vector<std::string>>(
                "station_names",
                std::vector<std::string>{});

        if (names.empty())
            throw std::runtime_error("No stations configured");

        for (const auto& name : names)
        {
            auto pose =
                node->declare_parameter<std::vector<double>>(
                    "stations." + name,
                    std::vector<double>{});

            // 检查坐标是否合法
            if (pose.size() != 3 ||
                !std::isfinite(pose[0]) ||
                !std::isfinite(pose[1]) ||
                !std::isfinite(pose[2]))
            {
                throw std::runtime_error(
                    "Invalid station: " + name);
            }

            // 保存站点
            stations_.emplace(name, pose);

            RCLCPP_INFO(
                node->get_logger(),
                "Station loaded: %s (%.2f, %.2f, %.2f)",
                name.c_str(),
                pose[0], pose[1], pose[2]);
        }
    }

    // 检查站点是否存在
    bool exists(const std::string& name) const
    {
        return stations_.find(name) != stations_.end();
    }

    // 根据站点名称获取导航坐标
    const std::vector<double>& get(
        const std::string& name) const
    {
        return stations_.at(name);
    }

    // 获取站点数量
    std::size_t size() const
    {
        return stations_.size();
    }

private:
    std::map<std::string, std::vector<double>> stations_;
};
