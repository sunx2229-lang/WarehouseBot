cmake_minimum_required(VERSION 3.8)
project(warehouse_robot_tasks)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(delivery_demo
    src/delivery_demo.cpp
)

ament_target_dependencies(delivery_demo
    rclcpp
    rclcpp_action
    nav2_msgs
    geometry_msgs
)

add_executable(delivery_station_demo
    src/delivery_station_demo.cpp
)

target_include_directories(delivery_station_demo
    PRIVATE include
)

ament_target_dependencies(delivery_station_demo
    rclcpp
    rclcpp_action
    nav2_msgs
    geometry_msgs
)

# 配送任务状态机
add_executable(delivery_fsm
    src/delivery_fsm.cpp
)

target_include_directories(delivery_fsm
    PRIVATE include
)

ament_target_dependencies(delivery_fsm
    rclcpp
    rclcpp_action
    nav2_msgs
    geometry_msgs
    std_msgs
)

add_executable(delivery_queue
    src/delivery_queue.cpp
)

target_include_directories(delivery_queue
    PRIVATE include
)

ament_target_dependencies(delivery_queue
    rclcpp
    rclcpp_action
    nav2_msgs
    geometry_msgs
    std_msgs
)

add_executable(delivery_manager
    src/delivery_manager.cpp
)

target_include_directories(delivery_manager
    PRIVATE include
)

ament_target_dependencies(delivery_manager
    rclcpp
    rclcpp_action
    nav2_msgs
    geometry_msgs
    std_msgs
)

install(
    TARGETS
        delivery_manager
        delivery_queue
        delivery_demo
        delivery_station_demo
        delivery_fsm
    DESTINATION lib/${PROJECT_NAME}
)

install(
    DIRECTORY config
    DESTINATION share/${PROJECT_NAME}
)

install(
    DIRECTORY include/
    DESTINATION include
)

install(
    DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
)

install(
    PROGRAMS
        scripts/wait_for_navigation.py
        scripts/delivery_dashboard.py
    DESTINATION share/${PROJECT_NAME}/scripts
)
ament_package()