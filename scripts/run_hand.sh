#!/usr/bin/env bash
# 핸드 전용 파이프라인 실행: 로봇 팔/머리는 ready 자세로 고정하고 손만 사람을 따른다. 창을 닫거나 Ctrl+C 하면 노드를 종료한다.
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec "${SCRIPT_DIR}/run_teleop.sh" --hand-only
