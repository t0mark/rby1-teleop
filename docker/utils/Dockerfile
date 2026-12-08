FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive
ENV PYTHONDONTWRITEBYTECODE=1

# RealSense ROS 드라이버, 시각화(RViz) 의존성 설치
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-realsense2-camera ros-jazzy-cv-bridge ros-jazzy-vision-msgs ros-jazzy-rviz2 \
        python3-opencv python3-colcon-common-extensions python3-pip \
    && rm -rf /var/lib/apt/lists/*

# 리타게팅 패키지 (viz 노드의 몸통 좌표계 계산용, 실행 시 src/retarget 마운트로 덮어씀)
COPY src/retarget /workspace/src/retarget
RUN pip install --no-cache-dir --no-deps --break-system-packages -e /workspace/src/retarget

# 셸 진입 시 ROS 환경 로드
RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc

WORKDIR /workspace
