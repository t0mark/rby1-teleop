cmake_minimum_required(VERSION 3.8)
project(rby1_teleop_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(vision_msgs REQUIRED)

# 메시지·서비스 생성 (vision 포즈, vr 조작자 포즈·손 키포인트, 제어 모드 서비스)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/HandPose.msg"
  "msg/HandPoseArray.msg"
  "msg/BodyPose.msg"
  "msg/BodyPoseArray.msg"
  "msg/OperatorPose.msg"
  "msg/HandKeypoints.msg"
  "srv/SetMode.srv"
  DEPENDENCIES std_msgs geometry_msgs vision_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
