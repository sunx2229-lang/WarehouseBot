
#include "warehouse_jps_planner/astar.hpp"

#include <iostream>
#include <cmath>
#include <stdexcept>

using namespace warehouse_jps_planner;

void check(
    const Grid& grid,
    Point start,
    Point goal,
    bool reachable,
    double expected,
    const char* name)
{
    auto r = astar(grid, start, goal);

    if (r.success != reachable)
        throw std::runtime_error(name);

    if (reachable)
    {
        // 检查路径起点和终点
        if (r.path.empty() ||
            !(r.path.front() == start) ||
            !(r.path.back() == goal))
        {
            throw std::runtime_error(name);
        }

        double cost = 0.0;

        // 逐步检查路径是否合法
        for (std::size_t i = 1;
             i < r.path.size(); ++i)
        {
            auto a = r.path[i - 1];
            auto b = r.path[i];

            if (!grid.can_step(a, b))
                throw std::runtime_error(name);

            cost += std::hypot(
                b.x - a.x,
                b.y - a.y);
        }

        // 检查路径代价
        if (std::abs(cost - r.cost) > 1e-9 ||
            std::abs(expected - r.cost) > 1e-9)
        {
            throw std::runtime_error(name);
        }
    }
    else if (!r.path.empty() ||
             !std::isinf(r.cost))
    {
        throw std::runtime_error(name);
    }

    std::cout << "PASS " << name
              << " | cost=" << r.cost
              << " | expanded=" << r.expanded
              << '\n';
}

int main()
{
    // 1. 空旷地图
    Grid grid(10, 10);

    check(
        grid, {0, 0}, {9, 9},
        true, 9 * std::sqrt(2.0),
        "open_diagonal");

    // 2. 绕过墙壁
    Grid wall(7, 5);

    for (int y = 0; y < 4; ++y)
        wall.set_blocked({3, y});

    check(
        wall, {1, 2}, {5, 2},
        true, 4 + 2 * std::sqrt(2.0),
        "detour");

    // 3. 完全不可达
    wall.set_blocked({3, 4});

    check(
        wall, {1, 2}, {5, 2},
        false, 0,
        "unreachable");

    // 4. 禁止穿角
    Grid corner(2, 2);

    corner.set_blocked({1, 0});
    corner.set_blocked({0, 1});

    check(
        corner, {0, 0}, {1, 1},
        false, 0,
        "no_corner_cutting");

    // 5. 起终点相同
    check(
        grid, {3, 3}, {3, 3},
        true, 0,
        "same_point");

    // 6. 起点位于障碍物
    check(
        corner, {1, 0}, {1, 1},
        false, 0,
        "blocked_start");

    // 7. 终点超出地图
    check(
        grid, {0, 0}, {10, 10},
        false, 0,
        "outside_goal");

    std::cout << "7/7 tests passed\n";

    return 0;
}
