#!/usr/bin/env bash
# Exports YOLOv8n (person-capable COCO model) to models/yolov8n.onnx (640x640, opset 12)
# using CPU-only PyTorch in a temporary virtualenv that is cleaned up afterward.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
MODELS_DIR="${REPO_ROOT}/models"
MODEL_NAME="${1:-yolov8n}"
OUT_ONNX="${MODELS_DIR}/${MODEL_NAME}.onnx"
EXPORT_VENV="/tmp/yolo_export_venv"
TMP_WORK="/tmp/yolo_export_work"

cleanup() {
    rm -rf "$EXPORT_VENV" "$TMP_WORK"
}
trap cleanup EXIT

mkdir -p "$MODELS_DIR"

if [ -f "$OUT_ONNX" ]; then
    echo "[prepare_yolo_model] Found existing model: $OUT_ONNX"
    ls -lh "$OUT_ONNX"
    exit 0
fi

echo "[prepare_yolo_model] Creating temporary CPU-only export venv..."
rm -rf "$EXPORT_VENV" "$TMP_WORK"
python3 -m venv "$EXPORT_VENV"

"${EXPORT_VENV}/bin/pip" install --no-cache-dir --upgrade pip >/dev/null
"${EXPORT_VENV}/bin/pip" install --no-cache-dir \
    torch torchvision --index-url https://download.pytorch.org/whl/cpu >/dev/null
"${EXPORT_VENV}/bin/pip" install --no-cache-dir ultralytics onnx onnxslim >/dev/null

echo "[prepare_yolo_model] Exporting ${MODEL_NAME}.pt -> ${OUT_ONNX} (imgsz=640, opset=12)..."
mkdir -p "$TMP_WORK"
cd "$TMP_WORK"
"${EXPORT_VENV}/bin/yolo" export model="${MODEL_NAME}.pt" format=onnx imgsz=640 opset=12 simplify=True

if [ ! -f "${TMP_WORK}/${MODEL_NAME}.onnx" ]; then
    echo "Error: ONNX export failed to produce ${TMP_WORK}/${MODEL_NAME}.onnx" >&2
    exit 1
fi

mv "${TMP_WORK}/${MODEL_NAME}.onnx" "$OUT_ONNX"
echo "[prepare_yolo_model] Exported successfully (temp venv cleaned up):"
ls -lh "$OUT_ONNX"
