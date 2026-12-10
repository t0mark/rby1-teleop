#!/bin/bash
# 컨테이너 엔트리포인트: conda(RoboStack ROS 2) 환경과 빌드된 워크스페이스를 활성화한 뒤 명령을 실행한다
set -e

# conda 환경 활성화 (activate.d 스크립트가 ROS 2 환경 변수를 설정한다)
eval "$(/opt/bin/micromamba shell hook -s bash)"
micromamba activate /opt/venv

# 컨테이너 시작 시 빌드한 워크스페이스 환경 추가 (빌드 전이면 건너뜀)
if [[ -f /root/ros_ws/install/setup.bash ]]; then
    source /root/ros_ws/install/setup.bash
fi

exec "$@"
