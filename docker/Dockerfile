FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive
ENV PYTHONDONTWRITEBYTECODE=1

# MuJoCo 뷰어(GLFW·OpenGL), pip, colcon 설치
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-pip python3-colcon-common-extensions libglfw3 libgl1 libegl1 \
    && rm -rf /var/lib/apt/lists/*

# MuJoCo 물리 엔진, 메시 변환(trimesh, 볼록 껍질용 scipy), 카메라 JPEG 압축(pillow) 설치 (ROS 패키지와 맞추려고 numpy 1.x 유지)
RUN pip install --no-cache-dir --break-system-packages "numpy<2" mujoco==3.17.0 trimesh scipy pillow

# 셸 진입 시 ROS 환경 로드
RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc

WORKDIR /workspace
