#!/usr/bin/env bash
# VR 파이프라인 실행: VR 헤드셋(WebXR)·글러브 입력으로 로봇 팔/머리/손을 움직인다.
# 노드(control, vr, [glove])를 실행한 뒤 로그를 보여준다. 로봇 제어 시작·해제는 VR 화면 버튼 또는 키로 한다.
# 실행 중 키 입력: [s] 로봇 제어 시작(/robot/start), [x] 로봇 제어 해제(/robot/stop), [r] 블록 초기화(--dev) (노드는 유지).
# 창을 닫거나 Ctrl+C 하면 로봇 제어 해제(/robot/stop) 후 노드를 종료한다 (컨테이너는 유지).
# 사용법: run_vr.sh [--dev] [--glove]
#   --dev  : 실제 로봇 대신 MuJoCo 시뮬(sim 브랜치 airlab_hw_sim, 테이블·블록)을 이 PC 에서 실행
#   --glove: Manus 글러브 손 입력 노드도 실행 (third_party/manus_sdk 로 만든 glove 이미지 필요)
set -euo pipefail

# 실행 옵션
DEV_MODE=false
GLOVE_MODE=false
for option in "$@"; do
    case "${option}" in
        --dev) DEV_MODE=true ;;
        --glove) GLOVE_MODE=true ;;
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

# 경로 설정 (스크립트 위치 기준, 시뮬 compose 는 sim 워크트리 기본 위치이며 SIM_COMPOSE_FILE 로 변경 가능)
SCRIPT_NAME="$(basename "${BASH_SOURCE[0]}" .sh)"
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
COMPOSE_FILE="${ROOT_DIR}/docker/compose.yml"
SIM_COMPOSE_FILE="${SIM_COMPOSE_FILE:-${ROOT_DIR}/../sim/docker/compose.yml}"
LOG_DIR="${ROOT_DIR}/logs/$(date +%Y%m%d_%H%M%S)"
CERT_FILE="${ROOT_DIR}/certs/server.crt"
# 컨테이너 안 워크스페이스 루트 (ROOT_DIR 마운트 위치)
CONTAINER_WORKSPACE_DIR=/workspace

# 대기 시간 [s]
BUILD_TIMEOUT_SEC=120
SIM_READY_TIMEOUT_SEC=60
CONTROL_READY_TIMEOUT_SEC=60
VR_READY_TIMEOUT_SEC=60
SERVICE_TIMEOUT_SEC=15
STOP_TIMEOUT_SEC=10

# 서비스 호출 컨테이너, 제어·vr·글러브·시뮬 컨테이너
SERVICE_CONTAINER=airlab_hw_control
CONTROL_CONTAINER=airlab_hw_control
VR_CONTAINER=airlab_hw_vr
GLOVE_CONTAINER=airlab_hw_glove
SIM_CONTAINER=airlab_hw_sim

# 키: 로봇 제어 시작(/robot/start), 해제(/robot/stop), 블록 초기화(/sim/reset_scene)
START_KEY=s
STOP_KEY=x
RESET_KEY=r

# 로그 패턴: 시뮬·control·vr 기동 완료/실패
SIM_READY_PATTERN="시뮬 노드 준비"
SIM_FAIL_PATTERN="Traceback|process has died"
CONTROL_READY_PATTERN="control 노드 기동 완료"
VR_READY_PATTERN="vr 노드 기동 완료"
NODE_FAIL_PATTERN="Traceback|기동 실패"

# 종료 대상 프로세스 패턴
CONTROL_PATTERN="rby1_control control_node|rby1_control/lib/rby1_control/control_node"
VR_PATTERN="vr_retarget vr_node|vr_retarget/lib/vr_retarget/vr_node"
GLOVE_PATTERN="glove_retarget glove_node|glove_retarget/lib/glove_retarget/glove_node"
SIM_INTERRUPT_PATTERN="ros2 launch rby1_sim"
SIM_NODE_PATTERN="ros2 launch rby1_sim|rby1_sim/lib/rby1_sim/sim_node"

# 종료 대상: "컨테이너 이름;SIGINT 패턴;프로세스 패턴" (입력 노드 → control → 시뮬 순)
STOP_TARGETS=(
    "${VR_CONTAINER};${VR_PATTERN};${VR_PATTERN}"
    "${GLOVE_CONTAINER};${GLOVE_PATTERN};${GLOVE_PATTERN}"
    "${CONTROL_CONTAINER};${CONTROL_PATTERN};${CONTROL_PATTERN}"
    "${SIM_CONTAINER};${SIM_INTERRUPT_PATTERN};${SIM_NODE_PATTERN}"
)

log() { echo "[${SCRIPT_NAME}] $*"; }

# 실패 메시지 확인 후 종료 (종료 시 노드 정리)
fail() {
    log "오류: $*"
    read -r -p "Enter 로 닫기" || true
    exit 1
}

# 서비스 호출 (std_srvs/Trigger), 실패해도 계속 진행
call_trigger_service() {
    local service_path=$1
    log "서비스 요청 (${service_path})"
    if service_response=$(docker exec -e ROS_DOMAIN_ID="${RUN_ROS_DOMAIN_ID}" "${SERVICE_CONTAINER}" \
            /ros_entrypoint.sh timeout "${SERVICE_TIMEOUT_SEC}" ros2 service call "${service_path}" std_srvs/srv/Trigger 2>&1); then
        log "응답: $(echo "${service_response}" | grep -o 'success=[^)]*' | tail -1)"
    else
        log "경고: ${service_path} 호출 실패 (control·시뮬 노드·네트워크 확인)"
    fi
}

# 컨테이너 시작 시 수행되는 ROS 패키지 빌드 완료 대기
wait_for_build() {
    local container_name=$1
    local waited_sec=0
    until docker exec "${container_name}" test -f /root/ros_ws/install/setup.bash; do
        if (( waited_sec >= BUILD_TIMEOUT_SEC )); then
            fail "${container_name} ROS 빌드 대기 시간 초과 (docker logs ${container_name} 확인)"
        fi
        sleep 1
        waited_sec=$((waited_sec + 1))
    done
}

# 로그 파일에 준비 패턴이 찍힐 때까지 대기 (실패 패턴·시간 초과 시 종료)
wait_for_log() {
    local node_name=$1 log_file=$2 ready_pattern=$3 fail_pattern=$4 timeout_sec=$5
    log "${node_name} 준비 대기 (최대 ${timeout_sec}초)"
    local waited_sec=0
    until grep -qE "${ready_pattern}" "${log_file}"; do
        if grep -qE "${fail_pattern}" "${log_file}" || (( waited_sec >= timeout_sec )); then
            fail "${node_name} 준비 실패 (로그 ${log_file})"
        fi
        sleep 1
        waited_sec=$((waited_sec + 1))
    done
    log "${node_name} 준비 완료 (${waited_sec}초)"
}

# conda 이미지(control·vr·glove) 노드 백그라운드 실행 (작업 폴더는 certs/ 기준인 워크스페이스 루트, 로그는 호스트 파일)
start_conda_node() {
    local node_name=$1 container_name=$2 package_name=$3 executable_name=$4
    wait_for_build "${container_name}"
    nohup docker exec -w "${CONTAINER_WORKSPACE_DIR}" -e PYTHONUNBUFFERED=1 -e ROS_DOMAIN_ID="${RUN_ROS_DOMAIN_ID}" "${container_name}" \
        /ros_entrypoint.sh ros2 run "${package_name}" "${executable_name}" > "${LOG_DIR}/${node_name}.log" 2>&1 &
    log "${node_name}: 실행 (${container_name}, 로그 ${LOG_DIR}/${node_name}.log)"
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
        call_trigger_service /robot/stop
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

        # 노드 프로세스에 SIGINT 전송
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

log "실행: VR$([[ "${GLOVE_MODE}" == true ]] && echo '+글러브'), ROS_DOMAIN_ID ${RUN_ROS_DOMAIN_ID}"

# 시뮬 뷰어 창을 띄울 수 있도록 X 접근 허용
if command -v xhost >/dev/null 2>&1; then
    xhost +local:docker >/dev/null
fi

# 컨테이너 기동 (이미 떠 있으면 유지, 글러브·dev 모드면 해당 컨테이너 포함)
COMPOSE_SERVICES=(control vr)
if [[ "${GLOVE_MODE}" == true ]]; then
    COMPOSE_SERVICES+=(glove)
fi
log "컨테이너 기동: ${COMPOSE_SERVICES[*]}"
docker compose -f "${COMPOSE_FILE}" up -d "${COMPOSE_SERVICES[@]}"
if [[ "${DEV_MODE}" == true ]]; then
    if [[ ! -f "${SIM_COMPOSE_FILE}" ]]; then
        fail "시뮬 compose 파일 없음: ${SIM_COMPOSE_FILE} (sim 브랜치 워크트리 위치 확인, SIM_COMPOSE_FILE 로 지정 가능)"
    fi
    log "dev 모드: 실제 로봇 대신 MuJoCo 시뮬 사용 (${SIM_COMPOSE_FILE})"
    docker compose -f "${SIM_COMPOSE_FILE}" up -d sim
fi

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

# dev 모드: 시뮬 노드(뷰어 포함) 백그라운드 실행 후 준비 대기
if [[ "${DEV_MODE}" == true ]]; then
    wait_for_build "${SIM_CONTAINER}"
    sim_log_file="${LOG_DIR}/sim.log"
    nohup docker exec -e PYTHONUNBUFFERED=1 -e ROS_DOMAIN_ID="${RUN_ROS_DOMAIN_ID}" "${SIM_CONTAINER}" bash -c \
        "source /opt/ros/jazzy/setup.bash && source /root/ros_ws/install/setup.bash && exec ros2 launch rby1_sim sim.launch.py" \
        > "${sim_log_file}" 2>&1 &
    log "sim: 실행 (${SIM_CONTAINER}, 로그 ${sim_log_file})"
    wait_for_log sim "${sim_log_file}" "${SIM_READY_PATTERN}" "${SIM_FAIL_PATTERN}" "${SIM_READY_TIMEOUT_SEC}"
fi

# control 노드 실행 후 하드웨어(실제 로봇 또는 시뮬) 연결 대기
start_conda_node control "${CONTROL_CONTAINER}" rby1_control control_node
wait_for_log control "${LOG_DIR}/control.log" "${CONTROL_READY_PATTERN}" "${NODE_FAIL_PATTERN}" "${CONTROL_READY_TIMEOUT_SEC}"

# HTTPS 인증서가 없으면 생성 (WebXR secure context)
if [[ ! -f "${CERT_FILE}" ]]; then
    log "HTTPS 인증서 생성 (${CERT_FILE})"
    docker exec -w "${CONTAINER_WORKSPACE_DIR}" "${VR_CONTAINER}" /ros_entrypoint.sh ros2 run vr_retarget make_https_cert
fi

# vr·글러브 노드 실행
start_conda_node vr "${VR_CONTAINER}" vr_retarget vr_node
wait_for_log vr "${LOG_DIR}/vr.log" "${VR_READY_PATTERN}" "${NODE_FAIL_PATTERN}" "${VR_READY_TIMEOUT_SEC}"
if [[ "${GLOVE_MODE}" == true ]]; then
    start_conda_node glove "${GLOVE_CONTAINER}" glove_retarget glove_node
fi

# 이번 실행 로그 백그라운드 실시간 출력
log "로그: ${LOG_DIR}"
tail -n +1 -F "${LOG_DIR}"/*.log &
tail_pid=$!

# 키 입력으로 로봇 제어 시작/해제·블록 초기화 (터미널 입력이 없으면 로그 출력만 대기, 신호를 받으면 바로 종료 처리)
log "키: [${START_KEY}] 로봇 제어 시작, [${STOP_KEY}] 로봇 제어 해제, [${RESET_KEY}] 블록 초기화(--dev), Ctrl+C 또는 창 닫기 → 노드 종료"
if [[ -t 0 ]]; then
    while read -rsn1 pressed_key; do
        case "${pressed_key}" in
            "${START_KEY}") call_trigger_service /robot/start ;;
            "${STOP_KEY}") call_trigger_service /robot/stop ;;
            "${RESET_KEY}")
                if [[ "${DEV_MODE}" == true ]]; then
                    call_trigger_service /sim/reset_scene
                fi
                ;;
        esac
    done
fi
wait "${tail_pid}"
