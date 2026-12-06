cmake_minimum_required(VERSION 3.8)
project(pose_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(vision_msgs REQUIRED)

# 메시지 생성
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/HandPose.msg"
  "msg/HandPoseArray.msg"
  "msg/BodyPose.msg"
  "msg/BodyPoseArray.msg"
  DEPENDENCIES std_msgs geometry_msgs vision_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
