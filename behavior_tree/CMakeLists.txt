cmake_minimum_required(VERSION 3.16)
project(spark_bt_pick_place LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# Locate BehaviorTree.CPP (supports ROS2 Humble apt install or standalone /usr install)
find_path(BT_INCLUDE_DIR NAMES behaviortree_cpp_v3/behavior_tree.h behaviortree_cpp/behavior_tree.h
          PATHS /opt/ros/humble/include /usr/include /usr/local/include
          PATH_SUFFIXES "" REQUIRED)
find_library(BT_LIBRARY NAMES behaviortree_cpp_v3 behaviortree_cpp
             PATHS /opt/ros/humble/lib /usr/lib /usr/local/lib
             PATH_SUFFIXES x86_64-linux-gnu aarch64-linux-gnu REQUIRED)

message(STATUS "BehaviorTree include: ${BT_INCLUDE_DIR}")
message(STATUS "BehaviorTree library: ${BT_LIBRARY}")

# 1. Safety & settle plugin (.so) loadable by Nav2 bt_navigator plugin_lib_names
add_library(pick_safety_bt SHARED src/safety_nodes.cpp)
target_include_directories(pick_safety_bt PRIVATE ${BT_INCLUDE_DIR})
target_compile_definitions(pick_safety_bt PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(pick_safety_bt ${BT_LIBRARY})

# 2. Arm bridge action plugin (.so) loadable by bt_navigator / standalone
add_library(arm_bridge_bt SHARED src/arm_nodes.cpp)
target_include_directories(arm_bridge_bt PRIVATE ${BT_INCLUDE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_compile_definitions(arm_bridge_bt PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(arm_bridge_bt ${BT_LIBRARY})

# 3. Standalone offline simulation & web monitor runner (pure simulation, never touches real chassis)
add_executable(bt_sim_runner src/bt_sim_runner.cpp)
target_include_directories(bt_sim_runner PRIVATE ${BT_INCLUDE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(bt_sim_runner ${BT_LIBRARY} dl pthread)

# 4. Optional ROS2 odometry plugin (only built when rclcpp & nav_msgs are available)
option(BUILD_ROS_ODOM_PLUGIN "Build ROS2 odometry BT plugin when rclcpp is present" ON)
if(BUILD_ROS_ODOM_PLUGIN)
    find_package(rclcpp QUIET)
    find_package(nav_msgs QUIET)
    find_package(geometry_msgs QUIET)
    if(rclcpp_FOUND AND nav_msgs_FOUND AND geometry_msgs_FOUND)
        include_directories(${rclcpp_INCLUDE_DIRS} ${nav_msgs_INCLUDE_DIRS} ${geometry_msgs_INCLUDE_DIRS} ${BT_INCLUDE_DIR})
        add_library(odom_io_bt SHARED src/ros_odom_bt.cpp)
        target_compile_definitions(odom_io_bt PRIVATE BT_PLUGIN_EXPORT)
        target_link_libraries(odom_io_bt ${BT_LIBRARY} ${rclcpp_LIBRARIES} ${nav_msgs_LIBRARIES} ${geometry_msgs_LIBRARIES} pthread)
        add_executable(test_ros_odom_settled tests/test_ros_odom_settled.cpp)
        target_link_libraries(test_ros_odom_settled ${BT_LIBRARY} ${rclcpp_LIBRARIES} dl pthread)
    else()
        message(STATUS "rclcpp/nav_msgs not found: skipping odom_io_bt ROS2 plugin (core plugins still build)")
    endif()
endif()

# 5. Standalone plugin unit tests (load .so via registerFromPlugin, no hardware required)
option(BUILD_PLUGIN_TESTS "Build plugin protocol unit tests" ON)
if(BUILD_PLUGIN_TESTS)
    enable_testing()
    add_executable(bt_v2_plugin_test tests/bt_v2_plugin_test.cpp)
    target_include_directories(bt_v2_plugin_test PRIVATE ${BT_INCLUDE_DIR})
    target_link_libraries(bt_v2_plugin_test ${BT_LIBRARY} pthread)

    add_executable(test_place_verified_port tests/test_place_verified_port.cpp)
    target_include_directories(test_place_verified_port PRIVATE ${BT_INCLUDE_DIR})
    target_link_libraries(test_place_verified_port ${BT_LIBRARY} pthread)

    add_test(NAME bt_v2_plugin_test COMMAND bt_v2_plugin_test ${CMAKE_CURRENT_BINARY_DIR})
endif()
