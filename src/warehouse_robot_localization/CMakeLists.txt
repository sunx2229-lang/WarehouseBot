cmake_minimum_required(VERSION 3.8)

project(warehouse_robot_localization)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(wheel_odometry_node
    src/wheel_odometry_node.cpp
)

ament_target_dependencies(wheel_odometry_node
    rclcpp
    sensor_msgs
    nav_msgs
    geometry_msgs
    tf2_ros
)

install(TARGETS wheel_odometry_node
    DESTINATION lib/${PROJECT_NAME}
)

# IMU 数据处理节点
add_executable(imu_filter_node
    src/imu_filter_node.cpp
)

ament_target_dependencies(imu_filter_node
    rclcpp
    sensor_msgs
)

install(TARGETS imu_filter_node
    DESTINATION lib/${PROJECT_NAME}
)

ament_package()