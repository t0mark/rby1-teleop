#!/usr/bin/env bash
# 로봇 PC(10.42.0.1)와 유선 ROS 통신을 위한 호스트 설정 (1회, sudo 필요).
#   1) 유선 포트 고정 IP 10.42.0.2/24 (게이트웨이 없음 → 인터넷은 Wi-Fi 유지)
#   2) DDS 큰 메시지용 UDP 소켓 버퍼 (로봇 PC 와 같은 값)
# 사용: sudo scripts/setup_robot_lan.sh <유선 포트 이름>   (포트 이름은 ip -br link 로 확인)
set -euo pipefail

CONNECTION_NAME=rby1-lan
LAN_ADDRESS=10.42.0.2/24
ROBOT_ADDRESS=10.42.0.1
SYSCTL_FILE=/etc/sysctl.d/60-ros-udp-buffers.conf

log() { echo "[setup_robot_lan] $*"; }

# 인자·권한 확인
if [[ $# -ne 1 ]]; then
    echo "사용: sudo $0 <유선 포트 이름>"
    ip -br link | grep -v -E '^(lo|docker|veth|br-)'
    exit 1
fi
if [[ ${EUID} -ne 0 ]]; then
    echo "sudo 로 실행해야 합니다"
    exit 1
fi
lan_interface="$1"

# 1) 유선 포트 고정 IP (기존 연결이 있으면 교체)
if nmcli -t -f NAME connection show | grep -qx "${CONNECTION_NAME}"; then
    log "기존 연결 ${CONNECTION_NAME} 삭제 후 다시 생성"
    nmcli connection delete "${CONNECTION_NAME}" >/dev/null
fi
nmcli connection add type ethernet ifname "${lan_interface}" con-name "${CONNECTION_NAME}" \
    ipv4.method manual ipv4.addresses "${LAN_ADDRESS}" ipv4.never-default yes ipv4.route-metric 100 \
    ipv6.method ignore >/dev/null
nmcli connection up "${CONNECTION_NAME}" >/dev/null
log "유선 연결 ${CONNECTION_NAME}: ${lan_interface} = ${LAN_ADDRESS}"

# 2) UDP 소켓 버퍼 (로봇 PC 와 같은 값)
cat > "${SYSCTL_FILE}" <<'EOF'
# ROS 2 (DDS) 큰 메시지 수신용 UDP 소켓 버퍼 최대·기본 크기
net.core.rmem_max = 33554432
net.core.wmem_max = 33554432
net.core.rmem_default = 8388608
net.core.wmem_default = 8388608
EOF
sysctl --system >/dev/null
log "UDP 버퍼: rmem_max $(sysctl -n net.core.rmem_max), wmem_max $(sysctl -n net.core.wmem_max)"

# 로봇 PC 연결 확인
if ping -c 2 -W 1 "${ROBOT_ADDRESS}" >/dev/null; then
    log "로봇 PC ${ROBOT_ADDRESS} 응답 OK"
else
    log "경고: 로봇 PC ${ROBOT_ADDRESS} 응답 없음 (케이블·로봇 쪽 유선 설정 확인)"
fi
