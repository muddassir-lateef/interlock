cmake_minimum_required(VERSION 3.8)
project(interlock_behavior_tree)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(interlock_interfaces REQUIRED)
find_package(nav2_behavior_tree REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(interlock_route_allowed_condition SHARED src/route_allowed_condition.cpp)
target_include_directories(interlock_route_allowed_condition PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_definitions(interlock_route_allowed_condition PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(interlock_route_allowed_condition
  behaviortree_cpp geometry_msgs interlock_interfaces nav2_behavior_tree nav2_util nav_msgs
  rclcpp tf2_ros)

install(TARGETS interlock_route_allowed_condition DESTINATION lib)
install(DIRECTORY trees DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
