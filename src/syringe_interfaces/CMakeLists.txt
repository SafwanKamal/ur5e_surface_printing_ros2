cmake_minimum_required(VERSION 3.8)
project(syringe_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SetExtrusion.srv"
  "srv/StartCyclicExtrusion.srv"
  "srv/SetFlow.srv"
  "srv/ForceControl.srv"
  "srv/SeekLimit.srv"
  "action/MovePlunger.action"
  "action/CyclePlunger.action"
  "action/DispenseVolume.action"
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
