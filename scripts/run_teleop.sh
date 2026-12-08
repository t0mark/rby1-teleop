#!/usr/bin/env bash
# 전체 파이프라인(camera+viz, pose, teleop)을 실행하고 로그를 보여준다. 창을 닫거나 Ctrl+C 하면 노드를 종료한다.
# 옵션은 start_pose.sh 로 그대로 전달한다 (예: --hand-only, --dev).
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

# 종료 시(창 닫기, Ctrl+C 포함) 노드 정리
trap '"${SCRIPT_DIR}/stop_pose.sh"' EXIT
trap 'exit 0' HUP INT TERM

# 노드 실행 (실패 시 메시지 확인 후 닫기)
if ! "${SCRIPT_DIR}/start_pose.sh" "$@"; then
    read -r -p "실행 실패, Enter 로 닫기"
    exit 1
fi

# 이번 실행 로그 실시간 출력
log_dir="$(ls -td "${ROOT_DIR}"/logs/*/ | head -1)"
echo "== 로그: ${log_dir} (Ctrl+C 또는 창 닫기 → 노드 종료)"
tail -n +1 -F "${log_dir}"*.log &
tail_pid=$!

# 신호를 받으면 바로 종료 처리되도록 백그라운드 tail 을 wait 로 대기
trap 'kill "${tail_pid}" 2>/dev/null; exit 0' HUP INT TERM
wait "${tail_pid}"
