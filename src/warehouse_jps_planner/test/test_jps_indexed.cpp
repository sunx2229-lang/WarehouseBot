
#include "warehouse_jps_planner/straight_index.hpp"

#include <iostream>
#include <random>
#include <cmath>
#include <stdexcept>

using namespace warehouse_jps_planner;

// 比较 A* 和 JPS 的搜索结果
void compare(
    const Grid& grid,
    Point s,
    Point g)
{
    auto a = astar(grid, s, g);
    auto j = jps_indexed(StraightIndex(grid), s, g);

    // 1. 可达性一致
    if (a.success != j.success)
        throw std::runtime_error(
            "Reachability mismatch");

    if (!j.success)
    {
        if (!j.path.empty() || !std::isinf(j.cost))
            throw std::runtime_error(
                "Invalid failure result");

        return;
    }

    // 2. 起终点正确
    if (j.path.empty() ||
        !(j.path.front() == s) ||
        !(j.path.back() == g))
    {
        throw std::runtime_error(
            "Invalid endpoints");
    }

    // 3. 路径连续且无碰撞
    double cost = 0.0;

    for (std::size_t i = 1;
         i < j.path.size(); ++i)
    {
        auto p = j.path[i - 1];
        auto q = j.path[i];

        if (!grid.can_step(p, q))
            throw std::runtime_error(
                "Illegal step");

        cost += std::hypot(
            q.x - p.x,
            q.y - p.y);
    }

    // 4. 最短路径代价一致
    if (std::abs(cost - j.cost) > 1e-8 ||
        std::abs(a.cost - j.cost) > 1e-8)
    {
        throw std::runtime_error(
            "Cost mismatch");
    }
}

int main()
{
    // 固定测试一：空旷地图
    Grid open(100, 100);

    compare(open, {0, 0}, {99, 73});

    auto a = astar(open, {0, 0}, {99, 73});
    auto j = jps(open, {0, 0}, {99, 73});

    std::cout
        << "Open map: A* expanded="
        << a.expanded
        << " JPS expanded="
        << j.expanded
        << " cost="
        << j.cost << '\n';

    // 固定测试二：绕墙
    Grid wall(7, 5);

    for (int y = 0; y < 4; ++y)
        wall.set_blocked({3, y});

    compare(wall, {1, 2}, {5, 2});

    // 固定测试三：不可达
    wall.set_blocked({3, 4});

    compare(wall, {1, 2}, {5, 2});

    // 固定测试四：绕开单侧障碍物
    Grid corner(2, 2);

    corner.set_blocked({1, 0});

    compare(corner, {0, 0}, {1, 1});

    // 固定测试五：禁止穿角
    corner.set_blocked({0, 1});

    compare(corner, {0, 0}, {1, 1});

    // 固定测试六：起终点相同
    compare(open, {3, 3}, {3, 3});

    // 固定测试七：起点被占用
    compare(corner, {1, 0}, {1, 1});

    // 固定测试八：终点越界
    compare(open, {0, 0}, {100, 100});

    std::cout << "8/8 fixed tests passed\n";

    // 1000 张随机地图
    std::mt19937 rng(42);

    std::uniform_int_distribution<int> coord(0, 39);

    int passed = 0;

    for (int i = 0; i < 1000; ++i)
    {
        Grid grid(40, 40);

        // 四种障碍物概率：10%、20%、30%、40%
        std::bernoulli_distribution blocked(
            0.1 + 0.1 * (i % 4));

        for (int y = 0; y < 40; ++y)
        {
            for (int x = 0; x < 40; ++x)
            {
                grid.set_blocked(
                    {x, y}, blocked(rng));
            }
        }

        Point s{coord(rng), coord(rng)};
        Point g{coord(rng), coord(rng)};

        grid.set_blocked(s, false);
        grid.set_blocked(g, false);

        try
        {
            compare(grid, s, g);
        }
        catch (const std::exception& e)
        {
            std::cerr
                << "FAIL map " << i
                << ": " << e.what() << '\n';

            return 1;
        }

        ++passed;
    }

    std::cout
        << passed
        << "/1000 random tests passed\n";

    return 0;
}
