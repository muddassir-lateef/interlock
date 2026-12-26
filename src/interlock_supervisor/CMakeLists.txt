cmake_minimum_required(VERSION 3.8)
project(interlock_supervisor)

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
find_package(nav2_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(supervisor src/audit_log.cpp src/main.cpp src/supervisor_node.cpp)
target_include_directories(supervisor PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(supervisor
  geometry_msgs interlock_interfaces nav_msgs nav2_msgs rclcpp rclcpp_action rclcpp_lifecycle sensor_msgs
  std_msgs std_srvs tf2 tf2_geometry_msgs tf2_ros)

install(TARGETS supervisor DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_ros REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  # Isolated, so that tests running side by side cannot hear each other.
  add_launch_test(test/test_supervisor.py TIMEOUT 400
    RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py")
endif()

ament_package()
