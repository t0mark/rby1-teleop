# 제어 노드 이미지 (control)
# 구성: RoboStack ROS 2 Jazzy(conda) + Pinocchio/CasADi + Pink(팔 IK)
# 코드는 이미지에 넣지 않고 마운트된 src/ 를 컨테이너 시작 시 빌드한다 (compose.yml)

FROM debian:bookworm-slim

ENV PYTHONDONTWRITEBYTECODE=1

# curl·bzip2: micromamba 설치용 / procps: 노드 프로세스 확인·종료(pgrep·pkill)
RUN apt-get update && apt-get install -y --no-install-recommends \
    ca-certificates \
    curl \
    bzip2 \
    procps \
    && rm -rf /var/lib/apt/lists/*

# micromamba 정적 바이너리 설치 (/opt/bin/micromamba)
RUN curl -Ls https://micro.mamba.pm/api/micromamba/linux-64/latest | tar -xj -C /opt bin/micromamba

# ROS 2 Jazzy(RoboStack) + IK 핵심 스택 + 인터페이스 빌드 도구 설치
RUN /opt/bin/micromamba create -y -p /opt/venv -c conda-forge -c robostack-jazzy \
    python=3.12 \
    pip \
    ros-jazzy-rclpy \
    ros-jazzy-rmw-fastrtps-cpp \
    ros-jazzy-std-msgs \
    ros-jazzy-std-srvs \
    ros-jazzy-sensor-msgs \
    ros-jazzy-geometry-msgs \
    ros-jazzy-vision-msgs \
    ros-jazzy-ros2cli-common-extensions \
    ros-jazzy-ament-cmake \
    ros-jazzy-rosidl-default-generators \
    colcon-common-extensions \
    cmake \
    make \
    cxx-compiler \
    c-compiler \
    pinocchio=4.1.0 \
    casadi=3.7.2 \
    numpy \
    scipy \
    && /opt/bin/micromamba clean -a -y

# conda 환경을 기본 python으로 사용하고 conda 환경의 공유 라이브러리를 우선 로드
ENV PATH=/opt/venv/bin:$PATH
ENV LD_LIBRARY_PATH=/opt/venv/lib

# 팔 미분 IK (rby1_control/ik/ik_solver.py)
RUN pip install --no-cache-dir \
    "pin-pink==4.4.0" \
    "qpsolvers[daqp]==4.13.0"

# ROS 2 환경 활성화 엔트리포인트
COPY ros_entrypoint.sh /ros_entrypoint.sh
RUN chmod +x /ros_entrypoint.sh
ENTRYPOINT ["/ros_entrypoint.sh"]

WORKDIR /workspace

CMD ["bash"]
