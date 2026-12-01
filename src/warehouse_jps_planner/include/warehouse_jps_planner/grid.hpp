
#pragma once

#include <vector>
#include <stdexcept>
#include <cstdint>
#include <cstddef>
#include <cstdlib>

namespace warehouse_jps_planner
{

struct Point
{
    int x, y;

    bool operator==(const Point& other) const
    {
        return x == other.x && y == other.y;
    }
};

class Grid
{
public:

    bool same_cells(const Grid& other) const
    {
        return width_ == other.width_ &&
            height_ == other.height_ &&
            cells_ == other.cells_;
    }
    
    int width() const
    {
        return width_;
    }

    int height() const
    {
        return height_;
    }

    Grid(int width, int height)
        : width_(width), height_(height)
    {
        if (width <= 0 || height <= 0)
            throw std::invalid_argument("Invalid grid size");

        cells_.resize(
            static_cast<std::size_t>(width) * height, 0);
    }

    // 判断坐标是否在地图内
    bool in_bounds(Point p) const
    {
        return p.x >= 0 && p.y >= 0 &&
               p.x < width_ && p.y < height_;
    }

    // 二维坐标转换为一维索引
    std::size_t index(Point p) const
    {
        return static_cast<std::size_t>(p.y) *
               width_ + p.x;
    }

    // 判断是否可以通行
    bool walkable(Point p) const
    {
        return in_bounds(p) && cells_[index(p)] == 0;
    }

    // 设置障碍物
    void set_blocked(Point p, bool blocked = true)
    {
        if (!in_bounds(p))
            throw std::out_of_range("Grid point outside map");

        cells_[index(p)] = blocked;
    }

    // 判断一步移动是否合法
    bool can_step(Point from, Point to) const
    {
        if (!walkable(from) || !walkable(to))
            return false;

        int dx = to.x - from.x;
        int dy = to.y - from.y;

        if (std::abs(dx) > 1 ||
            std::abs(dy) > 1 ||
            (dx == 0 && dy == 0))
        {
            return false;
        }

        // 禁止对角线穿角
        if (dx != 0 && dy != 0)
        {
            return walkable({from.x + dx, from.y}) &&
                   walkable({from.x, from.y + dy});
        }

        return true;
    }

    std::size_t size() const
    {
        return cells_.size();
    }

private:
    int width_, height_;
    std::vector<std::uint8_t> cells_;
};

}
