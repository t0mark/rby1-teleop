cmake_minimum_required(VERSION 3.10)
project(teleop_msgs)

# 의존 패키지
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# 서비스 인터페이스 생성 (robot_control teleop_msgs 중 이 워크스페이스가 쓰는 SetMode 만)
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SetMode.srv"
)

# 런타임 의존성 내보내기와 패키지 등록
ament_export_dependencies(rosidl_default_runtime)
ament_package()
