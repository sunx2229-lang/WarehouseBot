
#include "warehouse_jps_planner/straight_index.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <queue>

namespace warehouse_jps_planner
{

namespace
{

constexpr double SQRT2 = 1.4142135623730951;

// 八个搜索方向
constexpr std::array<Point, 8> DIRS{{
    {1,0}, {-1,0}, {0,1}, {0,-1},
    {1,1}, {1,-1}, {-1,1}, {-1,-1}
}};

// 获取方向符号
int sign(int x)
{
    return (x > 0) - (x < 0);
}

// 坐标相加
Point add(Point a, Point b)
{
    return {a.x + b.x, a.y + b.y};
}

// Octile 八方向距离
double octile(Point a, Point b)
{
    int dx = std::abs(a.x - b.x);
    int dy = std::abs(a.y - b.y);

    return std::max(dx, dy) +
           (SQRT2 - 1.0) * std::min(dx, dy);
}

// 判断侧面是否存在强制邻居
bool forced_side(
    const Grid& grid,
    Point p,
    Point d,
    Point side)
{
    return grid.walkable(add(p, side)) &&
           !grid.walkable({
               p.x - d.x + side.x,
               p.y - d.y + side.y
           });
}

// 沿指定方向寻找下一个跳点
std::optional<Point> jump(
    const Grid& grid,
    Point p,
    Point d,
    Point goal,
    const StraightIndex& index)
{
    const bool diagonal =
        d.x != 0 && d.y != 0;

    if (!diagonal)
        return index.jump(p, d, goal);

    while (grid.can_step(p, add(p, d)))
    {
        p = add(p, d);

        // 条件一：到达目标
        if (p == goal)
            return p;

        if (diagonal)
        {
            // 条件二：对角线搜索时，
            // 检查两个直线分量方向
            if (jump(grid, p, {d.x, 0}, goal, index) ||
                jump(grid, p, {0, d.y}, goal, index))
            {
                return p;
            }
        }
        else
        {
            // 条件三：发现强制邻居
            Point side{-d.y, d.x};

            if (forced_side(grid, p, d, side) ||
                forced_side(
                    grid, p, d,
                    {-side.x, -side.y}))
            {
                return p;
            }
        }
    }

    // 无法继续搜索
    return std::nullopt;
}

// 根据父节点方向进行邻居剪枝
std::vector<Point> directions(
    const Grid& grid,
    Point p,
    Point parent)
{
    std::vector<Point> out;

    auto add_dir = [&](Point d)
    {
        if (grid.can_step(p, add(p, d)))
            out.push_back(d);
    };

    // 起点没有父节点：检查全部方向
    if (parent.x < 0)
    {
        for (Point d : DIRS)
            add_dir(d);

        return out;
    }

    // 获取进入当前节点的方向
    Point d{
        sign(p.x - parent.x),
        sign(p.y - parent.y)
    };

    add_dir(d);

    if (d.x && d.y)
    {
        // 对角移动：三个自然邻居方向
        add_dir({d.x, 0});
        add_dir({0, d.y});
    }
    else
    {
        // 直线移动：检查两侧强制邻居
        Point side{-d.y, d.x};

        for (int s : {-1, 1})
        {
            Point n{
                s * side.x,
                s * side.y
            };

            if (forced_side(grid, p, d, n))
            {
                add_dir(n);
                add_dir(add(d, n));
            }
        }
    }

    return out;
}

// 优先队列节点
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

}

// JPS 主搜索函数
SearchResult jps_indexed(
    const StraightIndex& index,
    Point start,
    Point goal)
{
    const Grid& grid = index.grid();
    SearchResult result;

    // 检查起点和终点是否合法
    if (!grid.walkable(start) ||
        !grid.walkable(goal))
    {
        return result;
    }

    std::vector<double> g(
        grid.size(),
        std::numeric_limits<double>::infinity());

    std::vector<Point> parent(
        grid.size(), {-1, -1});

    std::priority_queue<Node> open;

    g[grid.index(start)] = 0.0;

    open.push({
        start,
        0.0,
        octile(start, goal)
    });

    while (!open.empty())
    {
        Node cur = open.top();
        open.pop();

        auto id = grid.index(cur.p);

        // 跳过过期节点
        if (cur.g > g[id])
            continue;

        ++result.expanded;

        // 找到目标
        if (cur.p == goal)
        {
            result.success = true;
            result.cost = cur.g;

            // 回溯跳点
            std::vector<Point> points;

            for (Point p = goal;
                 !(p == start);
                 p = parent[grid.index(p)])
            {
                points.push_back(p);
            }

            points.push_back(start);

            std::reverse(
                points.begin(),
                points.end());

            // 将跳点路径恢复为完整栅格路径
            result.path.push_back(start);

            for (std::size_t i = 1;
                 i < points.size(); ++i)
            {
                Point p = points[i - 1];
                Point end = points[i];

                Point d{
                    sign(end.x - p.x),
                    sign(end.y - p.y)
                };

                while (!(p == end))
                {
                    p = add(p, d);
                    result.path.push_back(p);
                }
            }

            return result;
        }

        // 获取剪枝后的搜索方向
        for (Point d :
             directions(grid, cur.p, parent[id]))
        {
            // 搜索下一个跳点
            auto jp = jump(
                grid, cur.p, d, goal, index);

            if (!jp)
                continue;

            auto next_id = grid.index(*jp);

            double new_g =
                cur.g + octile(cur.p, *jp);

            // 发现更短路径
            if (new_g < g[next_id])
            {
                g[next_id] = new_g;
                parent[next_id] = cur.p;

                open.push({
                    *jp,
                    new_g,
                    new_g + octile(*jp, goal)
                });
            }
        }
    }

    return result;
}

}
