#!/usr/bin/env bash
# 로봇 제어 해제 서비스(/robot/stop)를 호출한 뒤 포즈 추정 파이프라인 노드를 종료한다 (컨테이너는 유지).
set -uo pipefail

# 종료 대상 컨테이너와 대기 시간
CONTAINER_NAMES=(airlab_hw_utils airlab_hw_pose)
STOP_TIMEOUT_SEC=10
SERVICE_TIMEOUT_SEC=10
SERVICE_CONTAINER=airlab_hw_utils
NODE_PATTERN="ros2 launch (pose_estimation|teleop_retarget)|(pose_estimation|teleop_retarget|rby1_description)/lib|realsense2_camera_node|robot_state_publisher|static_transform_publisher|rviz2"

log() { echo "[stop_pose] $*"; }

# 로봇 제어 해제 먼저 (목표 입력이 끊기기 전에 로봇을 제어 해제 상태로)
if docker ps --format '{{.Names}}' | grep -qx "${SERVICE_CONTAINER}"; then
    log "로봇 제어 해제 요청 (/robot/stop)"
    if service_response=$(docker exec "${SERVICE_CONTAINER}" bash -c \
            "source /opt/ros/jazzy/setup.bash && timeout ${SERVICE_TIMEOUT_SEC} ros2 service call /robot/stop std_srvs/srv/Trigger" 2>&1); then
        log "응답: $(echo "${service_response}" | grep -o 'success=[^)]*' | tail -1)"
    else
        log "경고: /robot/stop 호출 실패 (로봇 PC 서비스·네트워크 확인)"
    fi
fi

for container_name in "${CONTAINER_NAMES[@]}"; do
    # 실행 중인 컨테이너만 처리
    if ! docker ps --format '{{.Names}}' | grep -qx "${container_name}"; then
        log "${container_name}: 컨테이너 없음 → 건너뜀"
        continue
    fi

    # launch 프로세스에 SIGINT 전송 (하위 노드까지 정상 종료)
    if ! docker exec "${container_name}" pgrep -f "${NODE_PATTERN}" >/dev/null; then
        log "${container_name}: 실행 중인 노드 없음"
        continue
    fi
    docker exec "${container_name}" pkill -INT -f "ros2 launch (pose_estimation|teleop_retarget)"

    # 종료 대기, 시간 초과 시 강제 종료
    waited_sec=0
    while docker exec "${container_name}" pgrep -f "${NODE_PATTERN}" >/dev/null; do
        if (( waited_sec >= STOP_TIMEOUT_SEC )); then
            log "${container_name}: 시간 초과 → 강제 종료"
            docker exec "${container_name}" pkill -KILL -f "${NODE_PATTERN}"
            break
        fi
        sleep 1
        waited_sec=$((waited_sec + 1))
    done
    log "${container_name}: 노드 종료 완료"
done
