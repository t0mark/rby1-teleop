#!/usr/bin/env bash
# VR+글러브 파이프라인 실행: VR 헤드셋(WebXR)으로 팔/머리, Manus 글러브로 손을 움직인다.
# run_vr.sh --glove 와 같다 (control, vr, glove 노드 실행, 키 입력·종료 처리도 동일).
# 사용법: run_vr_glove.sh [--dev]
#   --dev: 실제 로봇 대신 MuJoCo 시뮬(sim 브랜치 airlab_hw_sim, 테이블·블록)을 이 PC 에서 실행
set -euo pipefail

exec "$(dirname "${BASH_SOURCE[0]}")/run_vr.sh" --glove "$@"
