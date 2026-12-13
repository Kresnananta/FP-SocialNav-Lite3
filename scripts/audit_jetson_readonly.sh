#!/usr/bin/env bash
# Read-only audit script for DEEP Robotics Jueying Lite 3 Perception Host (Jetson Orin NX)
# Does NOT modify any workspace, launch, or configuration files on the robot.

set -u

OUT_FILE="/tmp/jetson_audit_dump.txt"

run_audit() {
    echo "============================================================"
    echo "LITE 3 PERCEPTION HOST READ-ONLY AUDIT"
    echo "Timestamp: $(date -Is)"
    echo "============================================================"

    echo -e "\n### 1. SYSTEM & NETWORK"
    hostname
    ip -4 -brief addr
    ip route
    df -h / /home
    free -h
    lscpu | grep -E "Model name|Architecture|CPU\(s\)" || true
    if command -v jetson_release >/dev/null 2>&1; then
        jetson_release
    elif [ -f /etc/nv_tegra_release ]; then
        cat /etc/nv_tegra_release
    fi

    echo -e "\n### 2. ROS ENVIRONMENT & WORKSPACES"
    echo "USER=$USER HOME=$HOME"
    echo "ROS_MASTER_URI=${ROS_MASTER_URI:-unset}"
    echo "ROS_IP=${ROS_IP:-unset}"
    echo "ROS_HOSTNAME=${ROS_HOSTNAME:-unset}"
    echo "ROS_PACKAGE_PATH=${ROS_PACKAGE_PATH:-unset}"
    ls -la "$HOME"
    echo "--- Catkin Workspaces ---"
    find "$HOME" -maxdepth 4 \( -name ".catkin_workspace" -o -name ".catkin_tools" \) 2>/dev/null || true
    echo "--- Autostart / Systemd / Bashrc ---"
    systemctl list-unit-files --state=enabled 2>/dev/null | grep -iE "ros|lite|ysc|nav|robot|realsense|lidar|bringup" || true
    [ -f /etc/rc.local ] && echo "--- /etc/rc.local ---" && cat /etc/rc.local || true
    echo "--- ~/.bashrc ROS lines ---"
    grep -nE "ROS|catkin|setup\.bash|source " "$HOME/.bashrc" 2>/dev/null || true

    echo -e "\n### 3. ACTIVE ROS GRAPH & TOPICS"
    if [ -f /opt/ros/noetic/setup.bash ]; then
        # shellcheck disable=SC1091
        set +u
        source /opt/ros/noetic/setup.bash
        for ws in "$HOME"/*/devel/setup.bash; do
            [ -f "$ws" ] && source "$ws"
        done
        set -u
    fi

    if command -v rosnode >/dev/null 2>&1 && rosnode list >/dev/null 2>&1; then
        echo "--- rosnode list ---"
        rosnode list
        echo "--- rostopic list ---"
        rostopic list
        for t in /cmd_vel /cmd_vel_corrected /scan /rslidar_points /camera/color/image_raw /camera/color/image_raw/compressed /camera/depth/image_rect_raw /camera/aligned_depth_to_color/image_raw /leg_odom /leg_odom2; do
            echo "--- rostopic info $t ---"
            rostopic info "$t" 2>&1 || true
        done
        echo "--- /camera/color/camera_info (1 msg) ---"
        timeout 3 rostopic echo -n 1 /camera/color/camera_info 2>&1 || echo "timeout/unavailable"
        echo "--- /camera/depth/camera_info (1 msg) ---"
        timeout 3 rostopic echo -n 1 /camera/depth/camera_info 2>&1 || echo "timeout/unavailable"
        echo "--- /camera/extrinsics/depth_to_color (1 msg) ---"
        timeout 3 rostopic echo -n 1 /camera/extrinsics/depth_to_color 2>&1 || echo "timeout/unavailable"
        echo "--- /tf_static frames ---"
        timeout 3 rostopic echo -n 1 /tf_static 2>&1 | grep -E "frame_id:|child_frame_id:" || true
        echo "--- move_base params ---"
        rosparam get /move_base 2>&1 | head -n 160 || true
    else
        echo "ROS master not reachable or rosnode unavailable."
    fi

    echo -e "\n### 4. MOVE_BASE / NAVIGATION CONFIG FILES IN HOME"
    find "$HOME" -maxdepth 6 -type f \( -iname "*move_base*" -o -iname "*costmap*" -o -iname "*planner*" -o -iname "*nav*" \) 2>/dev/null | head -n 80 || true

    echo -e "\n### 5. INSTALLED ROS & PYTHON ML PACKAGES"
    if command -v rospack >/dev/null 2>&1; then
        rospack list | grep -iE "dwa|teb|social|people|gmapping|slam|cartographer|costmap|move_base|realsense|rslidar" || true
    fi
    python3 --version
    python3 - <<'PYEOF'
mods = ["torch", "torchvision", "tensorrt", "cv2", "onnxruntime", "ultralytics", "scipy", "filterpy", "rospy", "tf2_ros", "people_msgs", "cv_bridge"]
for m in mods:
    try:
        mod = __import__(m)
        ver = getattr(mod, "__version__", "installed")
        extra = ""
        if m == "torch":
            extra = f" (cuda={mod.cuda.is_available()})"
        print(f"  [OK] {m}: {ver}{extra}")
    except Exception as e:
        print(f"  [NO] {m}: {e}")
PYEOF

    echo -e "\n============================================================"
    echo "END OF AUDIT (output saved to $OUT_FILE)"
    echo "============================================================"
}

run_audit | tee "$OUT_FILE"
