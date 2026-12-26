cmake_minimum_required(VERSION 3.8)
project(coaria_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MachineCommand.msg"
  "msg/MachineFeedback.msg"
  "srv/Step.srv"
  "srv/Reset.srv"
  "srv/SceneReset.srv"
  "srv/SceneStep.srv"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
