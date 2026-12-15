#!/usr/bin/env bash
# Records lightweight LZ4-compressed evaluation rosbags for Phase 5 physical lab trials.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
TRIALS_DIR="${REPO_ROOT}/bags/trials"
JETSON_IP="${JETSON_IP:-192.168.200.42}"
IMAGE_NAME="lite3_social_nav:noetic"

if [ "$#" -lt 3 ] || [ "${1:-}" = "-h" ] || [ "${1:-}" = "--help" ]; then
    cat <<EOF
Usage:
  ./scripts/record_trial_bag.sh <scenario> <mode> <rep> [duration_sec]

Examples:
  ./scripts/record_trial_bag.sh head_on mode_a 01 40
  ./scripts/record_trial_bag.sh head_on mode_b 01 40
  ./scripts/record_trial_bag.sh head_on mode_c 01 40
  ./scripts/record_trial_bag.sh overtaking mode_c 01 45
  ./scripts/record_trial_bag.sh crossing_group mode_c 01 45
EOF
    exit 0
fi

SCENARIO="$1"
MODE="$2"
REP="$3"
DURATION="${4:-40}"
BAG_REL="bags/trials/trial_${SCENARIO}_${MODE}_${REP}.bag"
BAG_HOST="${REPO_ROOT}/${BAG_REL}"

mkdir -p "$TRIALS_DIR"

TOPICS=(
    /social_nav/odom
    /leg_odom
    /social_nav/tracked_persons
    /social_nav/safety_status
    /cmd_vel
    /cmd_vel_nav
    /cmd_vel_sfm
    /cmd_vel_dryrun
    /move_base_simple/goal
    /move_base/goal
    /move_base/result
    /move_base/GlobalPlanner/plan
    /amcl_pose
    /scan
    /tf
    /tf_static
    /sensor_status/realsense_isalive
    /sensor_status/lidar_isalive
    /sensor_status/odom_isalive
)

echo "[record_trial_bag] Scenario=${SCENARIO} | Mode=${MODE} | Rep=${REP} | Duration=${DURATION}s"
echo "[record_trial_bag] Output: ${BAG_HOST}"

if [ -f /opt/ros/noetic/setup.bash ]; then
    set +u
    source /opt/ros/noetic/setup.bash
    [ -f "${REPO_ROOT}/devel/setup.bash" ] && source "${REPO_ROOT}/devel/setup.bash"
    set -u
    rosbag record --lz4 --duration="${DURATION}" -O "${BAG_HOST}" "${TOPICS[@]}"
    BAG_INFO="$(rosbag info "${BAG_HOST}")"
else
    LAPTOP_IP="${ROS_IP:-$(ip route get "$JETSON_IP" 2>/dev/null | awk '/src/ {for(i=1;i<=NF;i++) if($i=="src") {print $(i+1); exit}}')}"
    if [ -z "$LAPTOP_IP" ]; then
        echo "Error: Could not detect route to ${JETSON_IP}. Set ROS_IP explicitly." >&2
        exit 1
    fi
    ROS_MASTER_URI_VAL="${ROS_MASTER_URI:-http://${JETSON_IP}:11311}"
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
echo "[record_trial_bag] Saved: ${BAG_HOST}"
