cmake_minimum_required(VERSION 3.8)
project(interlock_arbiter)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(interlock_interfaces REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# Scaffold only: the node is Phase 2 work and has no source yet. When
# src/arbiter_node.cpp is written, enable this block.
#
# add_library(arbiter_component SHARED src/arbiter_node.cpp)
# target_include_directories(arbiter_component PUBLIC
#   $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
#   $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
# ament_target_dependencies(arbiter_component
#   geometry_msgs interlock_interfaces nav_msgs rclcpp rclcpp_components
#   sensor_msgs tf2_ros)
# rclcpp_components_register_node(arbiter_component
#   PLUGIN "interlock_arbiter::ArbiterNode"
#   EXECUTABLE arbiter_node)
# install(TARGETS arbiter_component
#   ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
# install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
