cmake_minimum_required(VERSION 3.20)

project(r600_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wconversion -Wno-sign-conversion -Wpedantic -Wnon-virtual-dtor -Woverloaded-virtual)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(action_msgs REQUIRED)

set(
  MSG_FILES
  "msg/BatteryFeedback.msg"
  "msg/ControlBoardFeedback.msg"
  "msg/LiftError.msg"
  "msg/LiftFeedback.msg"
  "msg/ProtectionStatus.msg"
  "msg/RobotFeedback.msg"
)

set(
  SRV_FILES
  "srv/SetCharging.srv"
  "srv/SetLED.srv"
)

set(
  ACTION_FILES
  "action/ControlLift.action"
)

rosidl_generate_interfaces(
  ${PROJECT_NAME}
  ${MSG_FILES}
  ${SRV_FILES}
  ${ACTION_FILES}
  DEPENDENCIES builtin_interfaces action_msgs
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
