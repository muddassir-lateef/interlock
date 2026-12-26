cmake_minimum_required(VERSION 3.8)
project(interlock_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(action_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ProposedAction.msg"
  "msg/Plan.msg"
  "msg/PredicateResult.msg"
  "msg/EnvelopeVerdict.msg"
  "msg/ApprovalRequest.msg"
  "msg/AuditRecord.msg"
  "srv/Approve.srv"
  "srv/CheckEnvelope.srv"
  "action/ExecutePlan.action"
  "action/Instruct.action"
  DEPENDENCIES builtin_interfaces action_msgs nav_msgs
)

ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
