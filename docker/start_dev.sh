#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
COMPOSE_FILE="${SCRIPT_DIR}/docker-compose.yml"
IMAGE_NAME="lite3_social_nav:noetic"
DEFAULT_JETSON_IP="192.168.200.42"

usage() {
    cat <<EOF
Usage:
  ./docker/start_dev.sh                              # Offline mode (local roscore / rosbag replay)
  ./docker/start_dev.sh --live                       # Live mode (default Jetson ${DEFAULT_JETSON_IP}, auto-detect laptop IP)
  ./docker/start_dev.sh --live <JETSON_IP> [LAPTOP_IP]
EOF
}

if [ "${1:-}" = "-h" ] || [ "${1:-}" = "--help" ]; then
    usage
    exit 0
fi

if [ "${1:-}" = "--live" ]; then
    export JETSON_IP="${2:-$DEFAULT_JETSON_IP}"
    if [ "$#" -ge 3 ]; then
        export ROS_IP="$3"
    else
        DETECTED_IP="$(ip route get "$JETSON_IP" 2>/dev/null | awk '/src/ {for(i=1;i<=NF;i++) if($i=="src") {print $(i+1); exit}}')"
        if [ -z "$DETECTED_IP" ]; then
            echo "Error: Could not auto-detect local IP route to ${JETSON_IP}. Pass <LAPTOP_IP> explicitly." >&2
            exit 1
        fi
        export ROS_IP="$DETECTED_IP"
    fi
    export ROS_MASTER_URI="http://${JETSON_IP}:11311"
    echo "[start_dev] Live mode -> ROS_MASTER_URI=${ROS_MASTER_URI}, ROS_IP=${ROS_IP}, host ubuntu=${JETSON_IP}"
else
    export JETSON_IP="${JETSON_IP:-127.0.0.1}"
    export ROS_MASTER_URI="${ROS_MASTER_URI:-http://localhost:11311}"
    export ROS_IP="${ROS_IP:-127.0.0.1}"
    echo "[start_dev] Offline mode -> ROS_MASTER_URI=${ROS_MASTER_URI}, ROS_IP=${ROS_IP}"
fi

if command -v xhost >/dev/null 2>&1 && [ -n "${DISPLAY:-}" ]; then
    xhost +local:docker >/dev/null 2>&1 || true
fi

if docker compose version >/dev/null 2>&1; then
    exec docker compose -f "$COMPOSE_FILE" run --rm ros1_dev
fi

exec docker run --rm -it \
    --name "lite3_ros1_noetic_$$" \
    --network host \
    --ipc host \
    -e "DISPLAY=${DISPLAY:-:0}" \
    -e "QT_X11_NO_MITSHM=1" \
    -e "ROS_MASTER_URI=${ROS_MASTER_URI}" \
    -e "ROS_IP=${ROS_IP}" \
    -v "${REPO_ROOT}:/ws:rw" \
    -v "/tmp/.X11-unix:/tmp/.X11-unix:rw" \
    --add-host "ubuntu:${JETSON_IP}" \
    "${IMAGE_NAME}"
