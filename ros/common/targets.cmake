# Build the very same core without the offline evaluator or Python embedding.
set(HSIO_EVALUATION OFF)
# Catkin defaults to shared libraries. Keep the standalone core in the node.
set(BUILD_SHARED_LIBS OFF)
get_filename_component(repo_root "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
add_subdirectory("${repo_root}" "${CMAKE_CURRENT_BINARY_DIR}/hsio_core")

add_library(hsio_bridge STATIC "${CMAKE_CURRENT_LIST_DIR}/bridge.cpp")
target_include_directories(hsio_bridge PUBLIC "${repo_root}")
target_compile_definitions(hsio_bridge PUBLIC HSIO_ROS=${HSIO_ROS})
target_link_libraries(hsio_bridge PUBLIC hsio)
add_executable(hsio_node node.cpp)
target_link_libraries(hsio_node PRIVATE hsio_bridge)

if(BUILD_TESTING)
    add_executable(hsio_messages "${CMAKE_CURRENT_LIST_DIR}/messages_test.cpp")
    target_link_libraries(hsio_messages PRIVATE hsio_bridge)
    add_test(NAME ros_messages COMMAND hsio_messages)
    add_executable(hsio_wire "${CMAKE_CURRENT_LIST_DIR}/wire_test.cpp")
    target_link_libraries(hsio_wire PRIVATE hsio_bridge)
    add_test(
        NAME ros_transport
        COMMAND
            bash "${CMAKE_CURRENT_LIST_DIR}/test_transport.sh" "${HSIO_ROS}"
            "$<TARGET_FILE:hsio_node>" "$<TARGET_FILE:hsio_wire>"
    )
    set_tests_properties(ros_transport PROPERTIES TIMEOUT 90)
endif()
