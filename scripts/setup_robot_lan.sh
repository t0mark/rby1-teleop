#!/usr/bin/env bash
# 로봇 PC(rby1.local)와 같은 대역(192.168.0.0/24) ROS 통신을 위한 호스트 설정 (1회, sudo 필요).
#   1) DDS 큰 메시지용 UDP 소켓 버퍼 (로봇 PC 와 같은 값)
#   2) docker/fastdds_lan.xml 화이트리스트 포트에 IPv4 주소가 있는지 확인
#   3) 로봇 PC 연결 확인
# 사용: sudo scripts/setup_robot_lan.sh
set -euo pipefail

ROBOT_HOSTNAME=rby1.local
SYSCTL_FILE=/etc/sysctl.d/60-ros-udp-buffers.conf
FASTDDS_PROFILE_FILE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/docker/fastdds_lan.xml"

log() { echo "[setup_robot_lan] $*"; }

# 권한 확인
if [[ ${EUID} -ne 0 ]]; then
    echo "sudo 로 실행해야 합니다"
    exit 1
fi

# 1) UDP 소켓 버퍼 (로봇 PC 와 같은 값)
cat > "${SYSCTL_FILE}" <<'EOF'
# ROS 2 (DDS) 큰 메시지 수신용 UDP 소켓 버퍼 최대·기본 크기
net.core.rmem_max = 33554432
net.core.wmem_max = 33554432
net.core.rmem_default = 8388608
net.core.wmem_default = 8388608
EOF
sysctl --system >/dev/null
log "UDP 버퍼: rmem_max $(sysctl -n net.core.rmem_max), wmem_max $(sysctl -n net.core.wmem_max)"

# 2) 화이트리스트 포트에 IPv4 주소가 있는지 확인
whitelist_interface=$(grep -oP '<interface>\K[^<]+(?=</interface>)' "${FASTDDS_PROFILE_FILE}" | head -n 1)
whitelist_interface_address=$(ip -4 -br addr show "${whitelist_interface}" 2>/dev/null | awk '{print $3}')
if [[ -n "${whitelist_interface_address}" ]]; then
    log "fastdds_lan.xml 화이트리스트 포트 ${whitelist_interface} = ${whitelist_interface_address}"
else
    log "경고: fastdds_lan.xml 포트 ${whitelist_interface} 에 IPv4 주소 없음 (현재 포트: $(ip -4 -br addr | grep -v -E '^(lo|docker|veth|br-|tailscale)' | awk '{print $1"="$3}' | xargs))"
fi

# 3) 로봇 PC 연결 확인
if ping -c 2 -W 1 "${ROBOT_HOSTNAME}" >/dev/null 2>&1; then
    log "로봇 PC ${ROBOT_HOSTNAME} ($(getent hosts "${ROBOT_HOSTNAME}" | awk '{print $1}')) 응답 OK"
else
    log "경고: 로봇 PC ${ROBOT_HOSTNAME} 응답 없음 (같은 공유기 대역 연결 확인)"
fi
