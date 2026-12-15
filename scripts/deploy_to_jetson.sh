#!/usr/bin/env bash
# Safely syncs lite3_social_nav into ~/social_nav_ws overlay on Jetson Orin NX
# without touching factory workspaces (/home/ysc/lite_cog).

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
PKG_SRC="${REPO_ROOT}/src/lite3_social_nav"

JETSON_HOST="${JETSON_HOST:-ysc@192.168.200.42}"
REMOTE_WS="~/social_nav_ws"
DO_BUILD=false
DRY_RUN=false

usage() {
    cat <<EOF
Usage:
  ./scripts/deploy_to_jetson.sh [--host user@ip] [--build] [--dry-run]

Options:
  --host <user@ip>   Override Jetson SSH target (default: ysc@192.168.200.42)
  --build            Run catkin_make in ~/social_nav_ws on Jetson after sync
  --dry-run          Preview rsync changes without transferring files
EOF
}

while [ "$#" -gt 0 ]; do
    case "$1" in
        --host)
            JETSON_HOST="$2"
            shift 2
            ;;
        --build)
            DO_BUILD=true
            shift
            ;;
        --dry-run)
            DRY_RUN=true
            shift
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "Unknown option: $1" >&2
            usage
            exit 1
            ;;
    esac
done

if [ ! -d "$PKG_SRC" ]; then
    echo "Error: Package directory not found at $PKG_SRC" >&2
    exit 1
fi

RSYNC_FLAGS=(-avz --delete --exclude "__pycache__" --exclude "*.pyc")
if [ "$DRY_RUN" = true ]; then
    RSYNC_FLAGS+=(--dry-run)
fi

echo "[deploy] Target: ${JETSON_HOST}:${REMOTE_WS}/src/lite3_social_nav"
if [ "$DRY_RUN" = false ]; then
    ssh "$JETSON_HOST" "mkdir -p ${REMOTE_WS}/src"
fi

rsync "${RSYNC_FLAGS[@]}" "${PKG_SRC}/" "${JETSON_HOST}:${REMOTE_WS}/src/lite3_social_nav/"

if [ -d "${REPO_ROOT}/maps" ]; then
    echo "[deploy] Syncing maps -> ${JETSON_HOST}:${REMOTE_WS}/maps"
    if [ "$DRY_RUN" = false ]; then
        ssh "$JETSON_HOST" "mkdir -p ${REMOTE_WS}/maps"
    fi
    rsync "${RSYNC_FLAGS[@]}" "${REPO_ROOT}/maps/" "${JETSON_HOST}:${REMOTE_WS}/maps/"
fi

if [ "$DO_BUILD" = true ] && [ "$DRY_RUN" = false ]; then
    echo "[deploy] Building overlay workspace on Jetson..."
    ssh "$JETSON_HOST" "bash -lc 'source /opt/ros/noetic/setup.bash && if [ -f /home/ysc/lite_cog/nav/devel/setup.bash ]; then source /home/ysc/lite_cog/nav/devel/setup.bash --extend; fi && cd ${REMOTE_WS} && catkin_make'"
fi

echo "[deploy] Done."
