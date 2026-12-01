
#include "warehouse_jps_planner/astar.hpp"
#include "warehouse_jps_planner/straight_index.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <stdexcept>

using namespace warehouse_jps_planner;

using Clock = std::chrono::steady_clock;

constexpr int BLOCKED_COST = 190;
constexpr int CASES = 100;
constexpr int WARMUP = 3;
constexpr int REPEATS = 11;

using Planner = SearchResult (*)(
    const Grid&, Point, Point);

// 检查路径是否合法
void validate(
    const Grid& grid,
    Point start,
    Point goal,
    const SearchResult& result)
{
    if (!result.success)
    {
        if (!result.path.empty() ||
            !std::isinf(result.cost))
            throw std::runtime_error("Invalid failure");

        return;
    }

    if (result.path.empty() ||
        !(result.path.front() == start) ||
        !(result.path.back() == goal))
    {
        throw std::runtime_error("Invalid endpoints");
    }

    double cost = 0.0;

    for (std::size_t i = 1;
         i < result.path.size(); ++i)
    {
        Point a = result.path[i - 1];
        Point b = result.path[i];

        if (!grid.can_step(a, b))
            throw std::runtime_error("Illegal step");

        cost += std::hypot(b.x - a.x, b.y - a.y);
    }

    if (std::abs(cost - result.cost) > 1e-8)
        throw std::runtime_error("Invalid path cost");
}

// 测量单次搜索耗时
double measure(
    Planner planner,
    const Grid& grid,
    Point start,
    Point goal,
    const SearchResult& expected)
{
    auto t0 = Clock::now();

    auto result = planner(grid, start, goal);

    auto t1 = Clock::now();

    if (result.success != expected.success ||
        (result.success &&
         std::abs(result.cost - expected.cost) > 1e-8))
    {
        throw std::runtime_error("Unstable result");
    }

    return std::chrono::duration<double, std::milli>(
        t1 - t0).count();
}

// 计算中位数
double median(std::vector<double> values)
{
    std::sort(values.begin(), values.end());

    return values[values.size() / 2];
}

const StraightIndex* active_index = nullptr;

SearchResult indexed(
    const Grid&, Point s, Point g)
{
    return jps_indexed(*active_index, s, g);
}

int main(int argc, char** argv)
{
    if (argc != 2)
    {
        std::cerr << "Usage: benchmark costmap.txt\n";
        return 1;
    }

    std::ifstream file(argv[1]);

    int width, height;
    double resolution;

    if (!(file >> width >> height >> resolution) ||
        width <= 0 || height <= 0 || resolution <= 0)
    {
        throw std::runtime_error("Invalid map file");
    }

    Grid grid(width, height);

    std::vector<Point> free_cells;

    // 读取原始 Costmap 并进行二值化
    for (int y = 0; y < height; ++y)
    {
        for (int x = 0; x < width; ++x)
        {
            int cost;

            if (!(file >> cost) ||
                cost < 0 || cost > 255)
            {
                throw std::runtime_error("Invalid cell");
            }

            bool blocked = cost >= BLOCKED_COST;

            grid.set_blocked({x, y}, blocked);

            if (!blocked)
                free_cells.push_back({x, y});
        }
    }

    if (free_cells.size() < 2)
        throw std::runtime_error("Not enough free cells");

    auto t0 = Clock::now();

    StraightIndex index(grid);

    auto t1 = Clock::now();

    active_index = &index;

    std::cerr << "Index build: "
              << std::chrono::duration<double, std::milli>(
                     t1 - t0).count()
              << " ms\\n";

    std::mt19937 rng(42);

    std::uniform_int_distribution<std::size_t> dist(
        0, free_cells.size() - 1);

    std::cout << std::setprecision(12);

    std::cout
        << "case,sx,sy,gx,gy,success,"
        << "astar_ms,jps_ms,"
        << "astar_expanded,jps_expanded,"
        << "astar_cost,jps_cost,"
        << "length_m\n";

    for (int i = 0; i < CASES; ++i)
    {
        Point s = free_cells[dist(rng)];
        Point g = free_cells[dist(rng)];

        while (s == g)
            g = free_cells[dist(rng)];

        // 先检查正确性
        auto a = astar(grid, s, g);
        auto j = indexed(grid, s, g);

        validate(grid, s, g, a);
        validate(grid, s, g, j);

        if (a.success != j.success ||
            (a.success &&
             std::abs(a.cost - j.cost) > 1e-8))
        {
            throw std::runtime_error(
                "Mismatch in case " + std::to_string(i));
        }

        // 预热
        for (int k = 0; k < WARMUP; ++k)
        {
            measure(astar, grid, s, g, a);
            measure(indexed, grid, s, g, j);
        }

        std::vector<double> a_times;
        std::vector<double> j_times;

        // 交替计时，减少运行顺序偏差
        for (int k = 0; k < REPEATS; ++k)
        {
            if (k % 2 == 0)
            {
                a_times.push_back(
                    measure(astar, grid, s, g, a));

                j_times.push_back(
                    measure(indexed, grid, s, g, j));
            }
            else
            {
                j_times.push_back(
                    measure(indexed, grid, s, g, j));

                a_times.push_back(
                    measure(astar, grid, s, g, a));
            }
        }

        // 保存每组实验数据
        std::cout
            << i << ','
            << s.x << ',' << s.y << ','
            << g.x << ',' << g.y << ','
            << a.success << ','
            << median(a_times) << ','
            << median(j_times) << ','
            << a.expanded << ','
            << j.expanded << ','
            << a.cost << ','
            << j.cost << ','
            << j.cost * resolution << '\n';
    }

    std::cerr
        << "PASS: 100/100 paired cases\n";

    return 0;
}
