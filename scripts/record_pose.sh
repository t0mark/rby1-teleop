#!/usr/bin/env bash
# 실행 중인 camera·pose 컨테이너 사용. 제어기와 리타게터는 시작하지 않는다.
set -eo pipefail
cd "$(dirname "$0")/.."
if [[ ${1:-} == --list || ${1:-} == --help ]]; then
    exec python3 scripts/record_pose.py "$@"
fi
setup='source /opt/ros/jazzy/setup.bash && source /root/ros_ws/install/setup.bash'
if [[ ${1:-} == --existing ]]; then
    shift
    domain=${ROS_DOMAIN_ID:-0}
else
    domain=${ROS_DOMAIN_ID:-42}
    for service in camera pose; do
        docker exec "airlab_hw_$service" test -f /root/ros_ws/install/setup.bash || {
            echo 'camera, pose 컨테이너와 빌드 상태를 확인하세요.' >&2
            exit 1
        }
    done
    if docker exec airlab_hw_camera pgrep -f '[r]ealsense2_camera_node' >/dev/null ||
       docker exec airlab_hw_pose pgrep -f '[/]pose_estimation/pose_node' >/dev/null; then
        echo '이미 실행 중인 노드가 있습니다. 해당 ROS_DOMAIN_ID와 --existing을 사용하세요.' >&2
        exit 1
    fi
    marker="/tmp/pose_record_$$"
    cleanup() {
        for service in pose camera; do
            docker exec "airlab_hw_$service" bash -c '
                if test -f "$1"; then
                    kill -INT "$(cat "$1")" || true
                    rm -f "$1"
                fi' _ "$marker" || true
        done
    }
    trap cleanup EXIT
    trap 'exit 130' INT TERM
    start_node() {
        docker exec -d -e ROS_DOMAIN_ID="$domain" "airlab_hw_$1" bash -c \
            "$setup && echo \$\$ > $marker && exec ros2 launch $2 > /workspace/logs/record_$1.log 2>&1"
    }
    mkdir -p logs
    start_node camera 'realsense2_camera rs_launch.py camera_namespace:=pose rgb_camera.color_profile:=640,480,60 enable_color:=true enable_depth:=false enable_infra1:=false enable_infra2:=false'
    start_node pose 'pose_estimation pose.launch.py'
fi
docker exec -it -e ROS_DOMAIN_ID="$domain" -e DISPLAY="${DISPLAY:-:0}" airlab_hw_camera bash -c \
    "$setup && exec python3 -u /workspace/scripts/record_pose.py \"\$@\"" _ "$@"
