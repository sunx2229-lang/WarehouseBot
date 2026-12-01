cmake_minimum_required(VERSION 3.8)
project(warehouse_jps_planner)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR
   CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pluginlib REQUIRED)

add_library(warehouse_jps_planner SHARED
    src/jps_planner.cpp
    src/jps.cpp
    src/astar.cpp
    src/jps_indexed.cpp
)

target_include_directories(warehouse_jps_planner
    PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

ament_target_dependencies(warehouse_jps_planner
    rclcpp
    rclcpp_lifecycle
    geometry_msgs
    nav_msgs
    nav2_core
    nav2_costmap_2d
    tf2_ros
    pluginlib
)

pluginlib_export_plugin_description_file(
    nav2_core
    jps_plugin.xml
)

install(
    TARGETS warehouse_jps_planner
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
)

install(
    DIRECTORY include/
    DESTINATION include
)

ament_package()