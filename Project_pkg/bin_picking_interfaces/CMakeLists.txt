cmake_minimum_required(VERSION 3.8)
project(bin_picking_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Part.msg"
  "msg/PartArray.msg"
  "msg/GraspOutcome.msg"
  "srv/InspectBin.srv"
  "srv/SelectPart.srv"
  "srv/FindDropPoint.srv"
  "srv/SimGrasp.srv"
  "action/MoveArm.action"
  "action/PickPart.action"
  "action/PlacePart.action"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
