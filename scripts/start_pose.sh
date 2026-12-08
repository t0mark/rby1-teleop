#!/usr/bin/env bash
# 포즈 추정 파이프라인(camera+viz, pose, teleop) 노드를 백그라운드로 실행하고 노드별 로그를 저장한다.
# pose 노드 추론 준비가 끝나면 로봇 제어 시작 서비스(/robot/start)를 호출하고, teleop 로그에 제어 상태 전이가 없으면 재요청한다.
# 사용법: start_pose.sh [--hand-only] [--dev]
#   --hand-only: 팔/머리는 ready 자세 고정, 손만 추종
#   --dev: 실제 로봇 대신 robot_control 의 robot·hand 서비스를 dev 모드(시뮬 로봇·손)로 이 PC 에서 실행
set -euo pipefail

# 실행 옵션
HAND_ONLY=false
DEV_MODE=false
for option in "$@"; do
    case "${option}" in
        --hand-only) HAND_ONLY=true ;;
        --dev) DEV_MODE=true ;;
        *) echo "[start_pose] 알 수 없는 옵션: ${option}"; exit 1 ;;
    esac
done

# 경로 설정 (스크립트 위치 기준)
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
COMPOSE_FILE="${ROOT_DIR}/docker/compose.yml"
LOG_DIR="${ROOT_DIR}/logs/$(date +%Y%m%d_%H%M%S)"
MANO_FILE="${ROOT_DIR}/checkpoints/fah/mano/MANO_RIGHT.pkl"
BUILD_TIMEOUT_SEC=120
POSE_READY_TIMEOUT_SEC=300
SERVICE_TIMEOUT_SEC=15
START_CONFIRM_TIMEOUT_SEC=20
START_MAX_ATTEMPTS=3
SERVICE_CONTAINER=airlab_hw_utils

# dev 모드 robot_control 컨테이너, 실행할 서비스, 기동 완료 / 실패 로그 패턴
ROBOT_CONTAINER=airlab_hw_robot
ROBOT_SERVICES=(robot hand)
ROBOT_READY_TIMEOUT_SEC=120
ROBOT_READY_PATTERN="robot 서비스 기동 완료"
ROBOT_FAIL_PATTERN="Traceback|기동 실패"

# pose 노드 추론 준비 완료 / 실패 로그 패턴
POSE_READY_PATTERN="포즈 추정 준비 완료"
POSE_FAIL_PATTERN="Traceback|process has died"

# 로봇 제어 시작 확인용 teleop 로그 패턴 (제어 상태 전이)
CONTROL_ACTIVE_PATTERN="제어 상태: (returning|following)"

# 실행 대상: "컨테이너 이름:패키지 이름:launch 파일 이름"
LAUNCH_TARGETS=(
    "airlab_hw_utils:pose_estimation:camera_viz"
    "airlab_hw_pose:pose_estimation:pose"
    "airlab_hw_pose:teleop_retarget:teleop"
)

log() { echo "[start_pose] $*"; }

# 컨테이너에서 viz 창을 띄울 수 있도록 X 접근 허용
if command -v xhost >/dev/null 2>&1; then
    xhost +local:docker >/dev/null
fi

# 컨테이너 기동 (이미 떠 있으면 유지, dev 모드면 시뮬 로봇 컨테이너 포함)
COMPOSE_SERVICES=(utils pose)
if [[ "${DEV_MODE}" == true ]]; then
    log "dev 모드: 실제 로봇 대신 robot_control dev(시뮬 로봇·손) 사용 (로봇 PC robot 서비스는 꺼 둘 것)"
    COMPOSE_SERVICES+=(robot)
fi
log "컨테이너 기동: ${COMPOSE_SERVICES[*]}"
docker compose -f "${COMPOSE_FILE}" up -d "${COMPOSE_SERVICES[@]}"

launched_count=0

# dev 모드: robot_control robot·hand 서비스 백그라운드 실행 (로그는 {서비스}.log)
if [[ "${DEV_MODE}" == true ]]; then
    for robot_service in "${ROBOT_SERVICES[@]}"; do
        # 중복 실행 방지
        if docker exec "${ROBOT_CONTAINER}" pgrep -f "teleop.${robot_service}_main" >/dev/null; then
            log "${robot_service}: 이미 실행 중 → 건너뜀 (scripts/stop_pose.sh 로 먼저 종료)"
            continue
        fi

        # 컨테이너 엔트리포인트로 conda ROS 환경을 불러와 서비스 실행
        mkdir -p "${LOG_DIR}"
        log_file="${LOG_DIR}/${robot_service}.log"
        nohup docker exec -e PYTHONUNBUFFERED=1 "${ROBOT_CONTAINER}" \
            /ros_entrypoint.sh python -m "teleop.${robot_service}_main" > "${log_file}" 2>&1 &
        log "${robot_service}: 실행 (${ROBOT_CONTAINER}, 로그 ${log_file})"
        launched_count=$((launched_count + 1))
    done

    # robot 서비스 기동 대기 (이번에 실행한 경우만, teleop 이 /robot/* 를 쓰기 전에 준비)
    robot_log_file="${LOG_DIR}/robot.log"
    if [[ -f "${robot_log_file}" ]]; then
        log "robot 서비스 기동 대기 (최대 ${ROBOT_READY_TIMEOUT_SEC}초)"
        waited_sec=0
        until grep -qE "${ROBOT_READY_PATTERN}" "${robot_log_file}"; do
            if grep -qE "${ROBOT_FAIL_PATTERN}" "${robot_log_file}" || (( waited_sec >= ROBOT_READY_TIMEOUT_SEC )); then
                log "오류: robot 서비스 기동 실패 (로그 ${robot_log_file})"
                exit 1
            fi
            sleep 1
            waited_sec=$((waited_sec + 1))
        done
        log "robot 서비스 기동 완료 (${waited_sec}초)"
    fi
fi

for target in "${LAUNCH_TARGETS[@]}"; do
    IFS=':' read -r container_name package_name launch_name <<< "${target}"
    launch_file="${launch_name}.launch.py"
    launch_args=""

    # 핸드 전용 실행이면 teleop 에 hand_only 전달
    if [[ "${launch_name}" == "teleop" && "${HAND_ONLY}" == true ]]; then
        log "핸드 전용 실행 (팔/머리 ready 자세 고정)"
        launch_args="hand_only:=true"
    fi

    # MANO 파일이 없으면 손 추론 제외
    if [[ "${launch_name}" == "pose" && ! -f "${MANO_FILE}" ]]; then
        log "경고: ${MANO_FILE} 없음 → 손 추론 제외 (enable_hand:=false)"
        launch_args="enable_hand:=false"
    fi

    # 컨테이너 시작 시 수행되는 ROS 패키지 빌드 완료 대기
    waited_sec=0
    until docker exec "${container_name}" test -f /root/ros_ws/install/setup.bash; do
        if (( waited_sec >= BUILD_TIMEOUT_SEC )); then
            log "오류: ${container_name} ROS 빌드 대기 시간 초과 (docker logs ${container_name} 확인)"
            exit 1
        fi
        sleep 1
        waited_sec=$((waited_sec + 1))
    done

    # 중복 실행 방지
    if docker exec "${container_name}" pgrep -f "ros2 launch ${package_name} ${launch_file}" >/dev/null; then
        log "${launch_name}: 이미 실행 중 → 건너뜀 (scripts/stop_pose.sh 로 먼저 종료)"
        continue
    fi

    # 노드 백그라운드 실행, 로그는 호스트 파일로 저장
    mkdir -p "${LOG_DIR}"
    log_file="${LOG_DIR}/${launch_name}.log"
    nohup docker exec -e PYTHONUNBUFFERED=1 "${container_name}" bash -c \
        "source /opt/ros/jazzy/setup.bash && source /root/ros_ws/install/setup.bash && exec ros2 launch ${package_name} ${launch_file} ${launch_args}" \
        > "${log_file}" 2>&1 &
    log "${launch_name}: 실행 (${container_name}, 로그 ${log_file})"
    launched_count=$((launched_count + 1))
done

# 새로 실행한 노드가 없으면 종료
if (( launched_count == 0 )); then
    log "새로 실행한 노드 없음"
    exit 0
fi

# pose 노드 추론 준비 대기 (이번에 실행한 경우만, 준비 전에 로봇이 추종에 들어가지 않도록)
pose_log_file="${LOG_DIR}/pose.log"
if [[ -f "${pose_log_file}" ]]; then
    log "pose 노드 추론 준비 대기 (최대 ${POSE_READY_TIMEOUT_SEC}초)"
    waited_sec=0
    until grep -qE "${POSE_READY_PATTERN}" "${pose_log_file}"; do
        if grep -qE "${POSE_FAIL_PATTERN}" "${pose_log_file}" || (( waited_sec >= POSE_READY_TIMEOUT_SEC )); then
            log "오류: pose 노드 준비 실패 → 로봇 제어 시작 안 함 (로그 ${pose_log_file})"
            exit 1
        fi
        sleep 1
        waited_sec=$((waited_sec + 1))
    done
    log "pose 노드 준비 완료 (${waited_sec}초)"
fi

# 로봇 제어 시작 서비스 호출 (응답 출력, 실패해도 노드는 유지)
call_robot_start() {
    log "로봇 제어 시작 요청 (/robot/start)"
    if service_response=$(docker exec "${SERVICE_CONTAINER}" bash -c \
            "source /opt/ros/jazzy/setup.bash && timeout ${SERVICE_TIMEOUT_SEC} ros2 service call /robot/start std_srvs/srv/Trigger" 2>&1); then
        log "응답: $(echo "${service_response}" | grep -o 'success=[^)]*' | tail -1)"
    else
        log "경고: /robot/start 호출 실패 (로봇 PC 또는 dev robot 서비스·네트워크 확인)"
    fi
}

# 제어 시작 확인: teleop 로그에 returning/following 전이가 찍힐 때까지 대기, 안 되면 재요청 (전원·서보 투입 직후 준비 실패 대응)
teleop_log_file="${LOG_DIR}/teleop.log"
if [[ -f "${teleop_log_file}" ]]; then
    start_confirmed=false
    for (( start_attempt = 1; start_attempt <= START_MAX_ATTEMPTS; start_attempt++ )); do
        state_line_count=$(grep -cE "${CONTROL_ACTIVE_PATTERN}" "${teleop_log_file}" || true)
        call_robot_start
        waited_sec=0
        while (( waited_sec < START_CONFIRM_TIMEOUT_SEC )); do
            if (( $(grep -cE "${CONTROL_ACTIVE_PATTERN}" "${teleop_log_file}" || true) > state_line_count )); then
                start_confirmed=true
                break
            fi
            sleep 1
            waited_sec=$((waited_sec + 1))
        done
        if [[ "${start_confirmed}" == true ]]; then
            log "로봇 제어 시작 확인 (${start_attempt}회차, ${waited_sec}초)"
            break
        fi
        log "경고: ${START_CONFIRM_TIMEOUT_SEC}초 동안 제어 상태 변화 없음 (${start_attempt}/${START_MAX_ATTEMPTS}회차)"
    done
    if [[ "${start_confirmed}" != true ]]; then
        log "오류: 로봇 제어 시작 실패 → 로봇 PC robot 로그 확인 (노드는 유지)"
    fi
else
    call_robot_start
fi

# 로그 확인 방법 안내
log "로그 폴더: ${LOG_DIR}"
log "실시간 확인: tail -f ${LOG_DIR}/*.log"
log "종료: ${ROOT_DIR}/scripts/stop_pose.sh (로봇 제어 해제 후 노드 종료)"
