#pragma once

#include "warehouse_jps_planner/astar.hpp"

namespace warehouse_jps_planner
{

SearchResult jps(
    const Grid& grid,
    Point start,
    Point goal);

}