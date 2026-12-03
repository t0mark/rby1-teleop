# 사람 인터페이스 이미지 (vr·glove 서비스)
# 구성: RoboStack ROS 2 Jazzy(conda) + aiortc(WebRTC) + aiohttp(HTTPS·시그널링)
#       + Manus SDK(장갑, reference/manusSDK/Python을 추가 빌드 컨텍스트로 받는다)
#       + Pinocchio·dex-retargeting(손 리타게팅, glove 서비스), numpy·scipy(팔 리타게팅, vr 서비스)
#       + teleop_msgs(ros/teleop_msgs를 추가 빌드 컨텍스트로 받아 colcon 빌드)

FROM debian:bookworm-slim

# curl·bzip2: micromamba 설치용 / libusb-1.0-0·libzmq5·libgomp1: libManusSDK 네이티브 런타임
RUN apt-get update && apt-get install -y --no-install-recommends \
    ca-certificates \
    curl \
    bzip2 \
    libusb-1.0-0 \
    libzmq5 \
    libgomp1 \
    && rm -rf /var/lib/apt/lists/*

# micromamba 정적 바이너리 설치 (/opt/bin/micromamba)
RUN curl -Ls https://micro.mamba.pm/api/micromamba/linux-64/latest | tar -xj -C /opt bin/micromamba

# ROS 2 Jazzy(RoboStack) + 좌표 변환·손 리타게팅 기구학 스택 + 인터페이스 빌드 도구 설치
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
    numpy \
    scipy \
    && /opt/bin/micromamba clean -a -y

# conda 환경을 기본 python으로 사용하고 conda 환경의 공유 라이브러리를 우선 로드
ENV PATH=/opt/venv/bin:$PATH
ENV LD_LIBRARY_PATH=/opt/venv/lib

# WebRTC DataChannel·HTTPS 정적 서빙·시그널링 + Manus SDK 바인딩 런타임(cffi)
RUN pip install --no-cache-dir \
    aiortc \
    aiohttp \
    cffi

# Manus 장갑 SDK (Python, Integrated 모드로 동글 직접 접속, 네이티브 바이너리 포함 폴더째 복사)
COPY --from=manus_sdk manus_sdk /opt/manus_sdk/manus_sdk
RUN cp -r /opt/manus_sdk/manus_sdk "$(python -c 'import site; print(site.getsitepackages()[0])')/" \
    && rm -rf /opt/manus_sdk

# 손 리타게팅 (glove 서비스)
# - torch(CPU): dex-retargeting 최적화 의존성 / six: dex-retargeting 내장 URDF 파서 의존성
# - dex_retargeting: 손 리타게팅 DexPilot (teleop/glove/hand_retargeter.py)
RUN pip install --no-cache-dir "torch==2.15.0" --index-url https://download.pytorch.org/whl/cpu \
    && pip install --no-cache-dir \
    "dex_retargeting==0.5.0" \
    six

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

WORKDIR /workspace

CMD ["bash"]
