#pragma once

#include "warehouse_jps_planner/grid.hpp"
#include <limits>

namespace warehouse_jps_planner
{

struct SearchResult
{
    bool success = false;

    std::vector<Point> path;

    double cost =
        std::numeric_limits<double>::infinity();

    std::size_t expanded = 0;
};

SearchResult astar(
    const Grid& grid,
    Point start,
    Point goal);

}