# 로봇 드라이버 이미지 (rby1_driver·inspire_driver·d455_camera)
# 구성: RoboStack ROS 2 Jazzy(conda, 메시지 패키지 빌드 도구 포함) + rby1-sdk(로봇 gRPC) + pymodbus(Inspire 손) + pyrealsense2(D455) + Pillow(JPEG 압축)
#       드라이버 패키지는 compose가 src/를 마운트해 컨테이너 시작 시 빌드한다

# 로봇 제어 API(rby1-sdk) 버전
ARG RBY1_SDK_VERSION=0.9.1

FROM debian:bookworm-slim
ARG RBY1_SDK_VERSION

# curl·bzip2: micromamba 설치용 / libusb-1.0-0: pyrealsense2 런타임 / procps: 노드 프로세스 확인·종료(pgrep·pkill)
RUN apt-get update && apt-get install -y --no-install-recommends \
    ca-certificates \
    curl \
    bzip2 \
    libusb-1.0-0 \
    procps \
    && rm -rf /var/lib/apt/lists/*

# micromamba 정적 바이너리 설치 (/opt/bin/micromamba)
RUN curl -Ls https://micro.mamba.pm/api/micromamba/linux-64/latest | tar -xj -C /opt bin/micromamba

# ROS 2 Jazzy(RoboStack) 런타임·launch·ament_python 빌드 도구 설치
# rosidl·ament_cmake·컴파일러: src/rby1_interfaces(전용 메시지) 빌드용
RUN /opt/bin/micromamba create -y -p /opt/venv -c conda-forge -c robostack-jazzy \
    python=3.12 \
    pip \
    ros-jazzy-rclpy \
    ros-jazzy-rmw-fastrtps-cpp \
    ros-jazzy-std-msgs \
    ros-jazzy-std-srvs \
    ros-jazzy-sensor-msgs \
    ros-jazzy-geometry-msgs \
    ros-jazzy-launch-ros \
    ros-jazzy-ros2cli-common-extensions \
    ros-jazzy-ament-cmake \
    ros-jazzy-rosidl-default-generators \
    ros-jazzy-rosidl-default-runtime \
    compilers \
    cmake \
    make \
    pkg-config \
    colcon-common-extensions \
    numpy \
    && /opt/bin/micromamba clean -a -y

# conda 환경을 기본 python으로 사용하고 conda 환경의 공유 라이브러리를 우선 로드, .pyc 생성 안 함
ENV PATH=/opt/venv/bin:$PATH
ENV LD_LIBRARY_PATH=/opt/venv/lib
ENV PYTHONDONTWRITEBYTECODE=1

# 로봇·손·카메라 하드웨어 의존성
# - rby1-sdk: 로봇 gRPC 제어 / pymodbus: Inspire RH56E2 Modbus TCP (3.x API) / pyrealsense2: D455 / pillow: 영상 JPEG 압축
RUN pip install --no-cache-dir \
    "rby1-sdk==${RBY1_SDK_VERSION}" \
    "pymodbus==3.16.2" \
    pyrealsense2 \
    pillow

# ROS 2 환경 활성화 엔트리포인트
COPY ros_entrypoint.sh /ros_entrypoint.sh
RUN chmod +x /ros_entrypoint.sh
ENTRYPOINT ["/ros_entrypoint.sh"]

WORKDIR /root/ros_ws

CMD ["bash"]
