cmake_minimum_required(VERSION 3.10)
project(teleop_msgs)

# 의존 패키지
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# 메시지·서비스 인터페이스 생성
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/OperatorPose.msg"
  "msg/HandKeypoints.msg"
  "srv/SetMode.srv"
  DEPENDENCIES std_msgs geometry_msgs
)

# 런타임 의존성 내보내기와 패키지 등록
ament_export_dependencies(rosidl_default_runtime)
ament_package()
