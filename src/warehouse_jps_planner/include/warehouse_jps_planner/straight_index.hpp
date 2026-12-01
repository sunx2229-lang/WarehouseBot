

#pragma once

#include "warehouse_jps_planner/jps.hpp"

#include <array>
#include <optional>
#include <cmath>

namespace warehouse_jps_planner
{

class StraightIndex
{
public:
    explicit StraightIndex(const Grid& grid)
        : grid_(grid), table_(grid.size())
    {
        build();
    }

    const Grid& grid() const
    {
        return grid_;
    }

    // O(1) 直线跳点查询
    std::optional<Point> jump(
        Point p, Point d, Point goal) const
    {
        int k = d.x > 0 ? 0 :
                d.x < 0 ? 1 :
                d.y > 0 ? 2 : 3;

        int v = table_[grid_.index(p)][k];

        int dx = goal.x - p.x;
        int dy = goal.y - p.y;

        int t = dx * d.x + dy * d.y;

        // 目标位于当前直线可达范围内
        if (t > 0 &&
            dx == d.x * t &&
            dy == d.y * t &&
            t <= std::abs(v))
        {
            return goal;
        }

        // 返回预先计算的强制跳点
        if (v > 0)
        {
            return Point{
                p.x + v * d.x,
                p.y + v * d.y
            };
        }

        return std::nullopt;
    }

private:
    Grid grid_;

    std::vector<std::array<int, 4>> table_;

    inline static constexpr std::array<Point, 4>
        DIRS{{{1,0}, {-1,0}, {0,1}, {0,-1}}};

    bool forced(
        Point p, Point d, Point side) const
    {
        return grid_.walkable({
                   p.x + side.x,
                   p.y + side.y
               }) &&
               !grid_.walkable({
                   p.x - d.x + side.x,
                   p.y - d.y + side.y
               });
    }

    void build()
    {
        int w = grid_.width();
        int h = grid_.height();

        // 分别构建四个方向
        for (int k = 0; k < 4; ++k)
        {
            Point d = DIRS[k];

            Point side{-d.y, d.x};

            for (int yi = 0; yi < h; ++yi)
            {
                for (int xi = 0; xi < w; ++xi)
                {
                    // 逆向扫描，复用相邻栅格结果
                    Point p{
                        d.x > 0 ? w - 1 - xi : xi,
                        d.y > 0 ? h - 1 - yi : yi
                    };

                    Point q{
                        p.x + d.x,
                        p.y + d.y
                    };

                    if (!grid_.can_step(p, q))
                        continue;

                    int& v =
                        table_[grid_.index(p)][k];

                    if (forced(q, d, side) ||
                        forced(q, d,
                            {-side.x, -side.y}))
                    {
                        v = 1;
                    }
                    else
                    {
                        int next =
                            table_[grid_.index(q)][k];

                        v = next > 0
                            ? next + 1
                            : next - 1;
                    }
                }
            }
        }
    }
};

SearchResult jps_indexed(
    const StraightIndex& index,
    Point start,
    Point goal);

}
