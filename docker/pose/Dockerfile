FROM nvidia/cuda:12.8.1-cudnn-devel-ubuntu24.04

ENV DEBIAN_FRONTEND=noninteractive
ENV LANG=C.UTF-8
ENV PYTHONDONTWRITEBYTECODE=1
# 공식 배포 체크포인트를 torch>=2.6에서 기존 방식(weights_only=False)으로 로드
ENV TORCH_FORCE_NO_WEIGHTS_ONLY_LOAD=1

# 시스템 패키지 설치
RUN apt-get update && apt-get install -y --no-install-recommends \
        curl gnupg ca-certificates git \
        python3-venv python3-pip python3-dev \
        libgl1 libglib2.0-0 \
        libegl1 libgles2 libglvnd0 libglu1-mesa \
    && rm -rf /var/lib/apt/lists/*

# ROS 2 Jazzy 저장소 등록 및 설치
RUN curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [arch=amd64 signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu noble main" > /etc/apt/sources.list.d/ros2.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-ros-base ros-jazzy-rmw-fastrtps-cpp ros-jazzy-cv-bridge ros-jazzy-vision-msgs \
        python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

# ROS 파이썬 패키지를 볼 수 있는 가상환경 생성
RUN python3 -m venv --system-site-packages /opt/venv
ENV PATH=/opt/venv/bin:$PATH

# PyTorch (CUDA 12.8, RTX 50 시리즈 지원) 설치
RUN pip install --no-cache-dir torch==2.7.0 torchvision==0.22.0 --index-url https://download.pytorch.org/whl/cu128

# FP8 양자화 (WiLoR 백본 선형층) 설치
RUN pip install --no-cache-dir torchao==0.11.0 --index-url https://download.pytorch.org/whl/cu128

# ROS(cv_bridge)와 ABI를 맞추기 위한 numpy 1.x 계열 고정 패키지 설치
RUN pip install --no-cache-dir 'numpy<2' 'matplotlib<3.10' 'contourpy<1.4' 'scipy<1.15' 'opencv-python<4.11' 'cython<3.1' ninja psutil packaging wheel 'setuptools<70'

# xtcocotools(WiLoR 의존성) 소스 빌드 (py3.12 wheel 없음, numpy 1.x 헤더로 빌드)
RUN pip install --no-cache-dir --no-build-isolation xtcocotools==1.14.3

# WiLoR 의존성 설치 (numpy 1.x 호환 버전 고정, pyrender용 pyglet 1.x)
COPY src/WiLoR/requirements.txt /tmp/wilor_requirements.txt
RUN pip install --no-cache-dir -r /tmp/wilor_requirements.txt \
        'numpy<2' 'matplotlib<3.10' 'contourpy<1.4' 'scipy<1.15' 'opencv-python<4.11' \
        'pandas<2.3' 'scikit-image<0.25' 'tifffile<2025' 'pyglet<2' dill

# Multi-HMR 의존성 설치 (smplx, einops 는 WiLoR 의존성으로 설치됨)
RUN pip install --no-cache-dir roma==1.8.0

# 손 리타게팅 (dex-retargeting, pinocchio 포함) 설치
RUN pip install --no-cache-dir dex_retargeting==0.4.6 'numpy<2'

# 마운트된 WiLoR 포크를 패키지로 사용 (Multi-HMR 은 노드가 MULTIHMR_DIR 을 경로에 추가)
ENV PYTHONPATH=/workspace/src/WiLoR

# 셸 진입 시 ROS 환경 로드
RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc

WORKDIR /workspace
