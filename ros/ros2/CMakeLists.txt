cmake_minimum_required(VERSION 3.16)
project(hsio_ros2 LANGUAGES CXX)
include(CTest)
set(ros_deps
    rclcpp
    sensor_msgs
    nav_msgs
    diagnostic_msgs
    std_srvs
)
find_package(ament_cmake REQUIRED)
foreach(dep IN LISTS ros_deps)
    find_package(${dep} REQUIRED)
endforeach()

set(HSIO_ROS 2)
include(../common/targets.cmake)
ament_target_dependencies(hsio_bridge PUBLIC ${ros_deps})
install(TARGETS hsio_node RUNTIME DESTINATION lib/${PROJECT_NAME})
ament_package()
