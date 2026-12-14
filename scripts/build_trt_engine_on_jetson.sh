#!/usr/bin/env bash
# Syncs models/yolov8n.onnx to Jetson Orin NX ~/social_nav_ws/models/ and compiles
# a TensorRT 8.5 FP16 .engine using trtexec.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
JETSON_HOST="${JETSON_HOST:-ysc@192.168.200.42}"
MODEL_BASENAME="${1:-yolov8n}"
LOCAL_ONNX="${REPO_ROOT}/models/${MODEL_BASENAME}.onnx"
REMOTE_MODELS="~/social_nav_ws/models"

if [ ! -f "$LOCAL_ONNX" ]; then
    echo "Error: Local ONNX not found at $LOCAL_ONNX. Run ./scripts/prepare_yolo_model.sh first." >&2
    exit 1
fi

echo "[trt_build] Syncing ${LOCAL_ONNX} -> ${JETSON_HOST}:${REMOTE_MODELS}/"
ssh "$JETSON_HOST" "mkdir -p ${REMOTE_MODELS}"
rsync -avz "$LOCAL_ONNX" "${JETSON_HOST}:${REMOTE_MODELS}/${MODEL_BASENAME}.onnx"

echo "[trt_build] Compiling TensorRT FP16 engine on Jetson Orin NX..."
ssh "$JETSON_HOST" "/usr/src/tensorrt/bin/trtexec --onnx=\$HOME/social_nav_ws/models/${MODEL_BASENAME}.onnx --saveEngine=\$HOME/social_nav_ws/models/${MODEL_BASENAME}_fp16.engine --fp16 --workspace=2048"

echo "[trt_build] Verifying remote engine file:"
ssh "$JETSON_HOST" "ls -lh ~/social_nav_ws/models/${MODEL_BASENAME}_fp16.engine"
