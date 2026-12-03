#!/bin/bash
# 컨테이너 엔트리포인트: conda(RoboStack ROS 2) 환경과 teleop_msgs 인터페이스를 활성화한 뒤 명령을 실행한다
set -e

# conda 환경 활성화 (activate.d 스크립트가 ROS 2 환경 변수를 설정한다)
eval "$(/opt/bin/micromamba shell hook -s bash)"
micromamba activate /opt/venv

# 커스텀 인터페이스 패키지 환경 추가
source /opt/ros_ws/install/setup.bash

exec "$@"
