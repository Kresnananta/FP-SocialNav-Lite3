#!/usr/bin/env bash
# Saves the active /map topic into maps/<map_name>.{pgm,yaml} and checks physical dimensions.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
MAP_NAME="${1:-lab_660x300}"
JETSON_IP="${JETSON_IP:-192.168.200.42}"
IMAGE_NAME="lite3_social_nav:noetic"

mkdir -p "${REPO_ROOT}/maps"

if [ -f /opt/ros/noetic/setup.bash ]; then
    # Running directly inside ROS 1 Noetic (Docker or Jetson)
    # shellcheck disable=SC1091
    set +u
    source /opt/ros/noetic/setup.bash
    [ -f "${REPO_ROOT}/devel/setup.bash" ] && source "${REPO_ROOT}/devel/setup.bash"
    set -u
    rosrun map_server map_saver -f "${REPO_ROOT}/maps/${MAP_NAME}"
else
    # Running on Ubuntu 24.04 host -> invoke map_saver inside Docker container
    LAPTOP_IP="${ROS_IP:-$(ip route get "$JETSON_IP" 2>/dev/null | awk '/src/ {for(i=1;i<=NF;i++) if($i=="src") {print $(i+1); exit}}')}"
    if [ -z "$LAPTOP_IP" ]; then
        LAPTOP_IP="127.0.0.1"
    fi
    ROS_MASTER_URI_VAL="${ROS_MASTER_URI:-http://${JETSON_IP}:11311}"
    echo "[save_lab_map] Saving /map via Docker (ROS_MASTER_URI=${ROS_MASTER_URI_VAL}, ROS_IP=${LAPTOP_IP})..."
    docker run --rm \
        -u "$(id -u):$(id -g)" \
        -e HOME=/tmp \
        --network host \
        -e "ROS_MASTER_URI=${ROS_MASTER_URI_VAL}" \
        -e "ROS_IP=${LAPTOP_IP}" \
        --add-host "ubuntu:${JETSON_IP}" \
        -v "${REPO_ROOT}:/ws:rw" \
        "${IMAGE_NAME}" \
        bash -c "rosrun map_server map_saver -f /ws/maps/${MAP_NAME}"
fi

YAML_FILE="${REPO_ROOT}/maps/${MAP_NAME}.yaml"
PGM_FILE="${REPO_ROOT}/maps/${MAP_NAME}.pgm"

if [ ! -f "$YAML_FILE" ] || [ ! -f "$PGM_FILE" ]; then
    echo "Error: Map files not created at ${YAML_FILE} / ${PGM_FILE}" >&2
    exit 1
fi

python3 - "$YAML_FILE" "$PGM_FILE" "$MAP_NAME" <<'PYEOF'
import os
import re
import sys

yaml_path, pgm_path, map_name = sys.argv[1], sys.argv[2], sys.argv[3]

with open(yaml_path, "r", encoding="utf-8") as f:
    yaml_text = f.read()

# Normalize image path to relative basename for portability across Docker & Jetson
yaml_text_norm = re.sub(
    r"^(\s*image\s*:\s*).*$",
    rf"\g<1>{os.path.basename(pgm_path)}",
    yaml_text,
    count=1,
    flags=re.MULTILINE,
)
if yaml_text_norm != yaml_text:
    with open(yaml_path, "w", encoding="utf-8") as f:
        f.write(yaml_text_norm)
    yaml_text = yaml_text_norm

res = 0.05
for line in yaml_text.splitlines():
    m = re.match(r"^\s*resolution\s*:\s*([0-9.eE+-]+)", line)
    if m:
        res = float(m.group(1))
        break

with open(pgm_path, "rb") as f:
    magic = f.readline().strip()
    tokens = []
    while len(tokens) < 3:
        line = f.readline()
        if not line:
            break
        line_str = line.decode("ascii", errors="ignore").split("#", 1)[0].strip()
        if line_str:
            tokens.extend(line_str.split())
    width, height, maxval = int(tokens[0]), int(tokens[1]), int(tokens[2])
    if magic == b"P5":
        data = f.read(width * height)
        occ = [(idx % width, idx // width) for idx, val in enumerate(data) if val < 50]
    else:
        vals = [int(v) for v in f.read().decode("ascii", errors="ignore").split()]
        occ = [(idx % width, idx // width) for idx, val in enumerate(vals[:width * height]) if val < 50]

print(f"[save_lab_map] Saved: {yaml_path} & {pgm_path}")
print(f"[save_lab_map] Resolution: {res:.3f} m/px | Full canvas: {width}x{height} px ({width*res:.2f}m x {height*res:.2f}m)")
if occ:
    xs = [p[0] for p in occ]
    ys = [p[1] for p in occ]
    occ_w = (max(xs) - min(xs) + 1) * res
    occ_h = (max(ys) - min(ys) + 1) * res
    print(f"[save_lab_map] Full SLAM occupied bounding box: {occ_w:.2f} m x {occ_h:.2f} m (open central test zone: 6.60 m x 3.00 m)")
else:
    print("[save_lab_map] Warning: No occupied wall pixels found in saved map!")
PYEOF
