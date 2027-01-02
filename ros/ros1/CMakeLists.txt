cmake_minimum_required(VERSION 3.16)
project(hsio_ros1 LANGUAGES CXX)
include(CTest)
set(ros_deps
    roscpp
    sensor_msgs
    nav_msgs
    diagnostic_msgs
    std_srvs
)
find_package(catkin REQUIRED COMPONENTS ${ros_deps})
catkin_package(CATKIN_DEPENDS ${ros_deps})

set(HSIO_ROS 1)
include(../common/targets.cmake)
target_include_directories(hsio_bridge SYSTEM PUBLIC ${catkin_INCLUDE_DIRS})
target_link_libraries(hsio_bridge PUBLIC ${catkin_LIBRARIES})
install(TARGETS hsio_node RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
