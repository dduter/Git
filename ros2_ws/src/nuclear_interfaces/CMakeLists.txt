cmake_minimum_required(VERSION 3.8)
project(nuclear_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/DoseReading.msg"
  "msg/DrumInspection.msg"
  "msg/SortDecision.msg"
  "msg/PatrolAlert.msg"
  "msg/FacilityState.msg"
  "msg/IntakeDrumStatus.msg"
  "msg/DrumVerdict.msg"
  "srv/EvaluateDrum.srv"
  "srv/QuerySlot.srv"
  "action/ScanAndSort.action"
  "action/ExecuteOverpack.action"
  "action/ForkliftTransport.action"
  "action/PatrolZone.action"
  "action/IntakeArmTask.action"
  "action/ForkliftNavigate.action"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
