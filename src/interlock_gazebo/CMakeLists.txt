cmake_minimum_required(VERSION 3.8)
project(interlock_gazebo)

find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

# The world and the navigation map come from the same file, so they cannot disagree.
set(generated ${CMAKE_CURRENT_BINARY_DIR}/generated)
add_custom_command(
  OUTPUT
    ${generated}/warehouse.sdf
    ${generated}/warehouse.pgm
    ${generated}/warehouse_map.yaml
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_warehouse.py
    ${CMAKE_CURRENT_SOURCE_DIR}/config/warehouse.yaml ${generated}
  DEPENDS scripts/generate_warehouse.py config/warehouse.yaml
)
add_custom_target(warehouse ALL DEPENDS ${generated}/warehouse.sdf)

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/pallet_detector scripts/generate_warehouse.py
  DESTINATION lib/${PROJECT_NAME})
install(FILES ${generated}/warehouse.sdf DESTINATION share/${PROJECT_NAME}/worlds)
install(FILES
  ${generated}/warehouse.pgm
  ${generated}/warehouse_map.yaml
  DESTINATION share/${PROJECT_NAME}/maps
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  ament_add_pytest_test(test_warehouse test/test_warehouse.py)
endif()

ament_package()
