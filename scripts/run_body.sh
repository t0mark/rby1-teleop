#!/usr/bin/env bash
# 휴먼 전용 파이프라인 실행: 팔/머리만 사람을 따르고 손 추론·명령은 끈다.
# 노드(camera+viz, pose, teleop)를 실행하고 pose 준비가 끝나면 로봇 제어 시작(/robot/start)을 요청한 뒤 로그를 보여준다.
# 실행 중 키 입력: [s] 로봇 제어 시작(/robot/start), [x] 로봇 제어 해제(/robot/stop) (노드는 유지).
# 창을 닫거나 Ctrl+C 하면 로봇 제어 해제(/robot/stop) 후 노드를 종료한다 (컨테이너는 유지).
# 사용법: run_body.sh [--dev]
#   --dev: 실제 로봇 대신 robot_control 의 robot·hand 서비스를 dev 모드(시뮬 로봇·손)로 이 PC 에서 실행
set -euo pipefail

# 실행 모드: 모드 이름, pose / teleop launch 인자
MODE_NAME="휴먼"
POSE_LAUNCH_ARGS="enable_hand:=false"
TELEOP_LAUNCH_ARGS="enable_hand:=false"

# 실행 옵션
DEV_MODE=false
for option in "$@"; do
    case "${option}" in
        --dev) DEV_MODE=true ;;
        *) echo "알 수 없는 옵션: ${option}"; exit 1 ;;
    esac
done

# ROS 도메인: dev 모드는 LAN 의 실제 로봇 PC 와 토픽·서비스가 섞이지 않도록 분리
LAN_ROS_DOMAIN_ID=0
DEV_ROS_DOMAIN_ID=1
RUN_ROS_DOMAIN_ID=${LAN_ROS_DOMAIN_ID}
if [[ "${DEV_MODE}" == true ]]; then
    RUN_ROS_DOMAIN_ID=${DEV_ROS_DOMAIN_ID}
fi

# 경로 설정 (스크립트 위치 기준)
SCRIPT_NAME="$(basename "${BASH_SOURCE[0]}" .sh)"
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
COMPOSE_FILE="${ROOT_DIR}/docker/compose.yml"
LOG_DIR="${ROOT_DIR}/logs/$(date +%Y%m%d_%H%M%S)"
MANO_FILE="${ROOT_DIR}/checkpoints/fah/mano/MANO_RIGHT.pkl"

# 대기 시간 [s], 제어 시작 재요청 횟수
BUILD_TIMEOUT_SEC=120
ROBOT_READY_TIMEOUT_SEC=120
POSE_READY_TIMEOUT_SEC=300
SERVICE_TIMEOUT_SEC=15
START_CONFIRM_TIMEOUT_SEC=20
START_MAX_ATTEMPTS=3
STOP_TIMEOUT_SEC=10

# 서비스 호출 컨테이너, dev 모드 robot_control 컨테이너·서비스
SERVICE_CONTAINER=airlab_hw_utils
ROBOT_CONTAINER=airlab_hw_robot
ROBOT_SERVICES=(robot hand)

# 로봇 제어 키: 시작(/robot/start), 해제(/robot/stop)
START_KEY=s
STOP_KEY=x

# 로그 패턴: robot 기동 완료/실패, pose 준비 완료/실패, teleop 제어 상태 전이
ROBOT_READY_PATTERN="robot 서비스 기동 완료"
ROBOT_FAIL_PATTERN="Traceback|기동 실패"
POSE_READY_PATTERN="포즈 추정 준비 완료"
POSE_FAIL_PATTERN="Traceback|process has died"
CONTROL_ACTIVE_PATTERN="제어 상태: (returning|following)"

# 실행 대상: "컨테이너 이름;패키지 이름;launch 이름;launch 인자"
LAUNCH_TARGETS=(
    "airlab_hw_utils;pose_estimation;camera_viz;"
    "airlab_hw_pose;pose_estimation;pose;${POSE_LAUNCH_ARGS}"
    "airlab_hw_pose;teleop_retarget;teleop;${TELEOP_LAUNCH_ARGS}"
)

# 종료 대상 프로세스 패턴 (SIGINT 대상 / 남은 프로세스 확인·강제 종료 대상)
POSE_INTERRUPT_PATTERN="ros2 launch (pose_estimation|teleop_retarget)"
POSE_NODE_PATTERN="ros2 launch (pose_estimation|teleop_retarget)|(pose_estimation|teleop_retarget|rby1_description)/lib|realsense2_camera_node|robot_state_publisher|static_transform_publisher|rviz2"
ROBOT_PATTERN="teleop\.(robot|hand)_main"

# 종료 대상: "컨테이너 이름;SIGINT 패턴;프로세스 패턴" (입력 노드 → robot_control 순)
STOP_TARGETS=(
    "airlab_hw_utils;${POSE_INTERRUPT_PATTERN};${POSE_NODE_PATTERN}"
    "airlab_hw_pose;${POSE_INTERRUPT_PATTERN};${POSE_NODE_PATTERN}"
    "airlab_hw_robot;${ROBOT_PATTERN};${ROBOT_PATTERN}"
)

log() { echo "[${SCRIPT_NAME}] $*"; }

# 실패 메시지 확인 후 종료 (종료 시 노드 정리)
fail() {
    log "오류: $*"
    read -r -p "Enter 로 닫기" || true
    exit 1
}

# 로봇 제어 서비스(/robot/start, /robot/stop) 호출, 실패해도 계속 진행
call_robot_service() {
    local service_name=$1
    log "로봇 제어 요청 (/robot/${service_name})"
    if service_response=$(docker exec -e ROS_DOMAIN_ID="${RUN_ROS_DOMAIN_ID}" "${SERVICE_CONTAINER}" bash -c \
            "source /opt/ros/jazzy/setup.bash && timeout ${SERVICE_TIMEOUT_SEC} ros2 service call /robot/${service_name} std_srvs/srv/Trigger" 2>&1); then
        log "응답: $(echo "${service_response}" | grep -o 'success=[^)]*' | tail -1)"
    else
        log "경고: /robot/${service_name} 호출 실패 (로봇 PC 또는 dev robot 서비스·네트워크 확인)"
    fi
}

# 로봇 제어 해제 후 노드 종료 (컨테이너는 유지)
stop_nodes() {
    # 정리 중 추가 시그널(창 닫힘 SIGHUP 반복, Ctrl+C 연타)로 정리가 끊기지 않도록 무시
    trap - EXIT
    trap "" HUP INT TERM
    set +e

    # 로그 출력 중지
    if [[ -n "${tail_pid:-}" ]]; then
        kill "${tail_pid}" 2>/dev/null
    fi

    # 로봇 제어 해제 먼저 (목표 입력이 끊기기 전에 로봇을 제어 해제 상태로)
    if docker ps --format '{{.Names}}' | grep -qx "${SERVICE_CONTAINER}"; then
        call_robot_service stop
    fi

    for target in "${STOP_TARGETS[@]}"; do
        IFS=";" read -r container_name interrupt_pattern node_pattern <<< "${target}"

        # 실행 중인 컨테이너·노드만 처리
        if ! docker ps --format '{{.Names}}' | grep -qx "${container_name}"; then
            continue
        fi
        if ! docker exec "${container_name}" pgrep -f "${node_pattern}" >/dev/null; then
            continue
        fi

        # launch·서비스 프로세스에 SIGINT 전송 (하위 노드까지 정상 종료)
        docker exec "${container_name}" pkill -INT -f "${interrupt_pattern}"

        # 종료 대기, 시간 초과 시 강제 종료
        waited_sec=0
        while docker exec "${container_name}" pgrep -f "${node_pattern}" >/dev/null; do
            if (( waited_sec >= STOP_TIMEOUT_SEC )); then
                log "${container_name}: 시간 초과 → 강제 종료"
                docker exec "${container_name}" pkill -KILL -f "${node_pattern}"
                break
            fi
            sleep 1
            waited_sec=$((waited_sec + 1))
        done
        log "${container_name}: 노드 종료 완료"
    done
}

log "실행 모드: ${MODE_NAME}, ROS_DOMAIN_ID ${RUN_ROS_DOMAIN_ID}"

# 컨테이너에서 viz 창을 띄울 수 있도록 X 접근 허용
if command -v xhost >/dev/null 2>&1; then
    xhost +local:docker >/dev/null
fi

# 컨테이너 기동 (이미 떠 있으면 유지, dev 모드면 시뮬 로봇 컨테이너 포함)
COMPOSE_SERVICES=(utils pose)
if [[ "${DEV_MODE}" == true ]]; then
    log "dev 모드: 실제 로봇 대신 robot_control dev(시뮬 로봇·손) 사용"
    COMPOSE_SERVICES+=(robot)
fi
log "컨테이너 기동: ${COMPOSE_SERVICES[*]}"
docker compose -f "${COMPOSE_FILE}" up -d "${COMPOSE_SERVICES[@]}"

# 중복 실행 방지 (다른 run_*.sh 가 실행 중이면 그 노드를 건드리지 않고 종료)
for target in "${STOP_TARGETS[@]}"; do
    IFS=";" read -r container_name interrupt_pattern node_pattern <<< "${target}"
    if docker ps --format '{{.Names}}' | grep -qx "${container_name}" \
            && docker exec "${container_name}" pgrep -f "${node_pattern}" >/dev/null; then
        log "오류: ${container_name} 에 노드 실행 중 → 실행 중인 run_*.sh 창을 먼저 닫을 것"
        exit 1
    fi
done

# 이후 종료 시(창 닫기, Ctrl+C, 오류 포함) 노드 정리
trap stop_nodes EXIT
trap 'exit 0' HUP INT TERM
mkdir -p "${LOG_DIR}"

# dev 모드: robot_control robot·hand 서비스 백그라운드 실행 후 robot 서비스 기동 대기 (로그는 {서비스}.log)
if [[ "${DEV_MODE}" == true ]]; then
    for robot_service in "${ROBOT_SERVICES[@]}"; do
        log_file="${LOG_DIR}/${robot_service}.log"
        nohup docker exec -e PYTHONUNBUFFERED=1 -e ROS_DOMAIN_ID="${RUN_ROS_DOMAIN_ID}" "${ROBOT_CONTAINER}" \
            /ros_entrypoint.sh python -m "teleop.${robot_service}_main" > "${log_file}" 2>&1 &
        log "${robot_service}: 실행 (${ROBOT_CONTAINER}, 로그 ${log_file})"
    done

    robot_log_file="${LOG_DIR}/robot.log"
    log "robot 서비스 기동 대기 (최대 ${ROBOT_READY_TIMEOUT_SEC}초)"
    waited_sec=0
    until grep -qE "${ROBOT_READY_PATTERN}" "${robot_log_file}"; do
        if grep -qE "${ROBOT_FAIL_PATTERN}" "${robot_log_file}" || (( waited_sec >= ROBOT_READY_TIMEOUT_SEC )); then
            fail "robot 서비스 기동 실패 (로그 ${robot_log_file})"
        fi
        sleep 1
        waited_sec=$((waited_sec + 1))
    done
    log "robot 서비스 기동 완료 (${waited_sec}초)"
fi

for target in "${LAUNCH_TARGETS[@]}"; do
    IFS=";" read -r container_name package_name launch_name launch_args <<< "${target}"

    # MANO 파일이 없으면 손 추론 제외
    if [[ "${launch_name}" == "pose" && ! -f "${MANO_FILE}" ]]; then
        log "경고: ${MANO_FILE} 없음 → 손 추론 제외 (enable_hand:=false)"
        launch_args="enable_hand:=false"
    fi

    # 컨테이너 시작 시 수행되는 ROS 패키지 빌드 완료 대기
    waited_sec=0
    until docker exec "${container_name}" test -f /root/ros_ws/install/setup.bash; do
        if (( waited_sec >= BUILD_TIMEOUT_SEC )); then
            fail "${container_name} ROS 빌드 대기 시간 초과 (docker logs ${container_name} 확인)"
        fi
        sleep 1
        waited_sec=$((waited_sec + 1))
    done

    # 노드 백그라운드 실행, 로그는 호스트 파일로 저장
    log_file="${LOG_DIR}/${launch_name}.log"
    nohup docker exec -e PYTHONUNBUFFERED=1 -e ROS_DOMAIN_ID="${RUN_ROS_DOMAIN_ID}" "${container_name}" bash -c \
        "source /opt/ros/jazzy/setup.bash && source /root/ros_ws/install/setup.bash && exec ros2 launch ${package_name} ${launch_name}.launch.py ${launch_args}" \
        > "${log_file}" 2>&1 &
    log "${launch_name}: 실행 (${container_name}, 인자 '${launch_args}', 로그 ${log_file})"
done

# pose 노드 추론 준비 대기 (준비 전에 로봇이 추종에 들어가지 않도록)
pose_log_file="${LOG_DIR}/pose.log"
log "pose 노드 추론 준비 대기 (최대 ${POSE_READY_TIMEOUT_SEC}초)"
waited_sec=0
until grep -qE "${POSE_READY_PATTERN}" "${pose_log_file}"; do
    if grep -qE "${POSE_FAIL_PATTERN}" "${pose_log_file}" || (( waited_sec >= POSE_READY_TIMEOUT_SEC )); then
        fail "pose 노드 준비 실패 → 로봇 제어 시작 안 함 (로그 ${pose_log_file})"
    fi
    sleep 1
    waited_sec=$((waited_sec + 1))
done
log "pose 노드 준비 완료 (${waited_sec}초)"

# 제어 시작 확인: teleop 로그에 returning/following 전이가 찍힐 때까지 대기, 안 되면 재요청 (전원·서보 투입 직후 준비 실패 대응)
teleop_log_file="${LOG_DIR}/teleop.log"
start_confirmed=false
for (( start_attempt = 1; start_attempt <= START_MAX_ATTEMPTS; start_attempt++ )); do
    state_line_count=$(grep -cE "${CONTROL_ACTIVE_PATTERN}" "${teleop_log_file}" || true)
    call_robot_service start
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

# 이번 실행 로그 백그라운드 실시간 출력
log "로그: ${LOG_DIR}"
tail -n +1 -F "${LOG_DIR}"/*.log &
tail_pid=$!

# 키 입력으로 로봇 제어 시작/해제 (터미널 입력이 없으면 로그 출력만 대기, 신호를 받으면 바로 종료 처리)
log "키: [${START_KEY}] 로봇 제어 시작, [${STOP_KEY}] 로봇 제어 해제, Ctrl+C 또는 창 닫기 → 노드 종료"
if [[ -t 0 ]]; then
    while read -rsn1 pressed_key; do
        case "${pressed_key}" in
            "${START_KEY}") call_robot_service start ;;
            "${STOP_KEY}") call_robot_service stop ;;
        esac
    done
fi
wait "${tail_pid}"
