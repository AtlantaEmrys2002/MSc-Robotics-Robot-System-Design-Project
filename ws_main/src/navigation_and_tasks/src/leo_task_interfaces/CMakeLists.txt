cmake_minimum_required(VERSION 3.8)
project(leo_task_interfaces)
find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/HSV.msg"
  "msg/Target.msg"
  "msg/Detection.msg"
  "msg/DetectionArray.msg"
  "srv/SubmitTarget.srv"
  "srv/RegisterBin.srv"
  "action/ManipulateObject.action"
  DEPENDENCIES geometry_msgs std_msgs
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
