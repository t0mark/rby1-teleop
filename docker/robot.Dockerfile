# 로봇 제어 이미지 (robot·hand 서비스)
# 구성: RoboStack ROS 2 Jazzy(conda) + Pinocchio/CasADi + Pink(팔 IK)
#       + rby1-sdk(로봇 gRPC) + pymodbus(Inspire 손) + pyrealsense2(D455) + Pillow(카메라 영상 JPEG 압축)
#       + teleop_msgs(ros/teleop_msgs를 추가 빌드 컨텍스트로 받아 colcon 빌드)
#       + teleop 코드·assets(추가 빌드 컨텍스트, 저장소를 마운트하면 마운트가 우선)

# 로봇 제어 API(rby1-sdk) 버전
ARG RBY1_SDK_VERSION=0.9.1

FROM debian:bookworm-slim
ARG RBY1_SDK_VERSION

# curl·bzip2: micromamba 설치용 / libusb-1.0-0: pyrealsense2 런타임 / procps: 서비스 프로세스 확인·종료(pgrep·pkill)
RUN apt-get update && apt-get install -y --no-install-recommends \
    ca-certificates \
    curl \
    bzip2 \
    libusb-1.0-0 \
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

# 로봇·손·카메라 하드웨어 의존성
# - rby1-sdk: 로봇 gRPC 제어 / pymodbus: Inspire RH56E2 Modbus TCP (3.x API) / pyrealsense2: D455
# - pillow: 카메라 영상 JPEG 압축 (teleop/camera/image_publisher.py)
RUN pip install --no-cache-dir \
    "rby1-sdk==${RBY1_SDK_VERSION}" \
    "pymodbus==3.16.2" \
    pyrealsense2 \
    pillow

# 팔 IK
# - pin-pink·qpsolvers[daqp]: 팔 미분 IK (teleop/ik/ik_solver.py)
RUN pip install --no-cache-dir \
    "pin-pink==4.4.0" \
    "qpsolvers[daqp]==4.13.0"

# teleop_msgs 인터페이스 빌드 (/opt/ros_ws/install)
COPY --from=ros_pkgs teleop_msgs /opt/ros_ws/src/teleop_msgs
RUN cd /opt/ros_ws \
    && /opt/bin/micromamba run -p /opt/venv colcon build --merge-install \
       --cmake-args -DBUILD_TESTING=OFF -DPython3_EXECUTABLE=/opt/venv/bin/python \
    && rm -rf build log

# ROS 2 환경 활성화 엔트리포인트
COPY ros_entrypoint.sh /ros_entrypoint.sh
RUN chmod +x /ros_entrypoint.sh
ENTRYPOINT ["/ros_entrypoint.sh"]

# teleop 코드·로봇 모델(URDF·메시) 포함 (저장소 마운트 없이 이미지만으로 실행)
COPY --from=teleop_src . /workspace/teleop
COPY --from=assets . /workspace/assets

WORKDIR /workspace

CMD ["bash"]
