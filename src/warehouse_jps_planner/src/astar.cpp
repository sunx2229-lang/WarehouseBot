
#include "warehouse_jps_planner/astar.hpp"

#include <algorithm>
#include <cmath>
#include <queue>

namespace warehouse_jps_planner
{

namespace
{

constexpr double SQRT2 = 1.4142135623730951;

// 优先队列中的搜索节点
struct Node
{
    Point p;
    double g, f;

    bool operator<(const Node& other) const
    {
        if (f == other.f)
            return g < other.g;

        return f > other.f;
    }
};

// Octile 八方向距离
double heuristic(Point a, Point b)
{
    int dx = std::abs(a.x - b.x);
    int dy = std::abs(a.y - b.y);

    return std::max(dx, dy) +
           (SQRT2 - 1.0) * std::min(dx, dy);
}

}

SearchResult astar(
    const Grid& grid,
    Point start,
    Point goal)
{
    SearchResult result;

    // 检查起点和终点
    if (!grid.walkable(start) ||
        !grid.walkable(goal))
    {
        return result;
    }

    const double inf =
        std::numeric_limits<double>::infinity();

    // 保存每个节点的最小累计代价
    std::vector<double> g_score(grid.size(), inf);

    // 保存父节点
    std::vector<Point> parent(
        grid.size(), {-1, -1});

    // 优先队列
    std::priority_queue<Node> open;

    g_score[grid.index(start)] = 0.0;

    open.push({
        start,
        0.0,
        heuristic(start, goal)
    });

    while (!open.empty())
    {
        Node current = open.top();
        open.pop();

        // 跳过已经过期的队列记录
        if (current.g >
            g_score[grid.index(current.p)])
        {
            continue;
        }

        ++result.expanded;

        // 找到目标
        if (current.p == goal)
        {
            result.success = true;
            result.cost = current.g;

            // 回溯路径
            Point p = goal;

            while (!(p == start))
            {
                result.path.push_back(p);
                p = parent[grid.index(p)];
            }

            result.path.push_back(start);

            std::reverse(
                result.path.begin(),
                result.path.end());

            return result;
        }

        // 遍历八邻域
        for (int dy = -1; dy <= 1; ++dy)
        {
            for (int dx = -1; dx <= 1; ++dx)
            {
                Point next{
                    current.p.x + dx,
                    current.p.y + dy
                };

                if (!grid.can_step(current.p, next))
                    continue;

                double step =
                    (dx != 0 && dy != 0)
                    ? SQRT2 : 1.0;

                double new_g = current.g + step;

                auto id = grid.index(next);

                // 发现更短路径
                if (new_g < g_score[id])
                {
                    g_score[id] = new_g;
                    parent[id] = current.p;

                    open.push({
                        next,
                        new_g,
                        new_g + heuristic(next, goal)
                    });
                }
            }
        }
    }

    // 无可达路径
    return result;
}

}
