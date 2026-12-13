#!/usr/bin/env bash
set -e

# Source base ROS 1 Noetic environment
if [ -f /opt/ros/noetic/setup.bash ]; then
    # shellcheck disable=SC1091
    source /opt/ros/noetic/setup.bash
fi

# Source workspace overlay if built
if [ -f /ws/devel/setup.bash ]; then
    # shellcheck disable=SC1091
    source /ws/devel/setup.bash
fi

echo "=================================================="
echo " Lite 3 Social Nav - ROS 1 Noetic Dev Container"
echo " ROS_DISTRO=${ROS_DISTRO:-unknown}"
echo " ROS_MASTER_URI=${ROS_MASTER_URI:-unset}"
echo " ROS_IP=${ROS_IP:-unset}"
echo "=================================================="

exec "$@"
