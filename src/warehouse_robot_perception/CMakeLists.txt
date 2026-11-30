cmake_minimum_required(VERSION 3.8)

project(warehouse_robot_perception)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(laser_perception_node
    src/laser_perception_node.cpp
)

ament_target_dependencies(laser_perception_node
    rclcpp
    sensor_msgs
    std_msgs
)

install(TARGETS laser_perception_node
    DESTINATION lib/${PROJECT_NAME}
)

ament_package()