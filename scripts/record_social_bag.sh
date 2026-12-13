#!/usr/bin/env bash
# Records LZ4-compressed ROS 1 dataset bags from Lite 3 for offline development & evaluation.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
BAGS_DIR="${REPO_ROOT}/bags"
JETSON_IP="${JETSON_IP:-192.168.200.42}"
IMAGE_NAME="lite3_social_nav:noetic"

if [ "$#" -lt 1 ] || [ "${1:-}" = "-h" ] || [ "${1:-}" = "--help" ]; then
    cat <<EOF
Usage:
  ./scripts/record_social_bag.sh <scenario_name> [duration_sec]

Examples:
  ./scripts/record_social_bag.sh 01_static_human 20
  ./scripts/record_social_bag.sh 02_head_on 25
  ./scripts/record_social_bag.sh 03_overtaking 25
  ./scripts/record_social_bag.sh 04_crossing_group 30
EOF
    exit 0
fi

SCENARIO="$1"
DURATION="${2:-25}"
BAG_REL="bags/${SCENARIO}.bag"
BAG_HOST="${REPO_ROOT}/${BAG_REL}"

mkdir -p "$BAGS_DIR"

TOPICS=(
    /camera/color/image_raw/compressed
    /camera/color/camera_info
    /camera/depth/image_rect_raw
    /camera/depth/camera_info
    /camera/extrinsics/depth_to_color
    /scan
    /leg_odom
    /leg_odom2
    /imu/data
    /tf
    /tf_static
    /sensor_status/realsense_isalive
    /sensor_status/lidar_isalive
    /sensor_status/odom_isalive
)

echo "[record_social_bag] Scenario: ${SCENARIO} | Duration: ${DURATION}s | Output: ${BAG_HOST}"

if [ -f /opt/ros/noetic/setup.bash ]; then
    # Running inside ROS 1 Noetic (Docker or Jetson)
    # shellcheck disable=SC1091
    set +u
    source /opt/ros/noetic/setup.bash
    [ -f "${REPO_ROOT}/devel/setup.bash" ] && source "${REPO_ROOT}/devel/setup.bash"
    set -u
    rosbag record --lz4 --duration="${DURATION}" -O "${BAG_HOST}" "${TOPICS[@]}"
    BAG_INFO="$(rosbag info "${BAG_HOST}")"
else
    # Running on Ubuntu 24.04 host -> invoke rosbag inside Docker container as current UID:GID
    LAPTOP_IP="${ROS_IP:-$(ip route get "$JETSON_IP" 2>/dev/null | awk '/src/ {for(i=1;i<=NF;i++) if($i=="src") {print $(i+1); exit}}')}"
    if [ -z "$LAPTOP_IP" ]; then
        echo "Error: Could not auto-detect route to ${JETSON_IP}. Set ROS_IP explicitly." >&2
        exit 1
    fi
    ROS_MASTER_URI_VAL="${ROS_MASTER_URI:-http://${JETSON_IP}:11311}"
    echo "[record_social_bag] Using Docker (ROS_MASTER_URI=${ROS_MASTER_URI_VAL}, ROS_IP=${LAPTOP_IP})"
    BAG_INFO="$(docker run --rm \
        -u "$(id -u):$(id -g)" \
        -e HOME=/tmp \
        --network host \
        -e "ROS_MASTER_URI=${ROS_MASTER_URI_VAL}" \
        -e "ROS_IP=${LAPTOP_IP}" \
        --add-host "ubuntu:${JETSON_IP}" \
        -v "${REPO_ROOT}:/ws:rw" \
        "${IMAGE_NAME}" \
        bash -c "rosbag record --lz4 --duration=${DURATION} -O /ws/${BAG_REL} ${TOPICS[*]} && rosbag info /ws/${BAG_REL}")"
fi

echo "============================================================"
echo "$BAG_INFO"
echo "============================================================"

REQUIRED_CHECK=(
    "/camera/color/image_raw/compressed"
    "/camera/color/camera_info"
    "/camera/depth/image_rect_raw"
    "/camera/depth/camera_info"
    "/scan"
    "/leg_odom"
    "/tf_static"
)

MISSING=0
for topic in "${REQUIRED_CHECK[@]}"; do
    if echo "$BAG_INFO" | grep -qF "$topic"; then
        echo "[PASS] $topic"
    else
        echo "[WARN] Missing required topic: $topic"
        MISSING=1
    fi
done

if echo "$BAG_INFO" | grep -qF "/camera/extrinsics/depth_to_color"; then
    echo "[PASS] /camera/extrinsics/depth_to_color"
else
    echo "[NOTE] /camera/extrinsics/depth_to_color not captured (static fallback from Phase 1.1 audit will be used)"
fi

if [ "$MISSING" -eq 0 ]; then
    echo "[record_social_bag] Dataset verification PASSED: ${BAG_HOST}"
else
    echo "[record_social_bag] Dataset verification completed with warnings." >&2
fi
