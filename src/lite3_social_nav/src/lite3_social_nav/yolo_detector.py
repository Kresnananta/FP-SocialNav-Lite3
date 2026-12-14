"""YOLO person detector supporting ONNX Runtime and TensorRT FP16 engines."""

import os
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np


def letterbox(
    image: np.ndarray,
    new_shape: Tuple[int, int] = (640, 640),
    color: Tuple[int, int, int] = (114, 114, 114),
) -> Tuple[np.ndarray, float, Tuple[float, float]]:
    """Resize and pad image keeping aspect ratio for YOLO input."""
    h, w = image.shape[:2]
    target_h, target_w = int(new_shape[0]), int(new_shape[1])

    ratio = min(float(target_w) / float(w), float(target_h) / float(h))
    new_unpad_w = int(round(w * ratio))
    new_unpad_h = int(round(h * ratio))

    pad_w = (target_w - new_unpad_w) / 2.0
    pad_h = (target_h - new_unpad_h) / 2.0

    if (w, h) != (new_unpad_w, new_unpad_h):
        resized = cv2.resize(image, (new_unpad_w, new_unpad_h), interpolation=cv2.INTER_LINEAR)
    else:
        resized = image

    top = int(round(pad_h - 0.1))
    bottom = int(round(pad_h + 0.1))
    left = int(round(pad_w - 0.1))
    right = int(round(pad_w + 0.1))

    padded = cv2.copyMakeBorder(
        resized, top, bottom, left, right, cv2.BORDER_CONSTANT, value=color
    )
    return padded, ratio, (pad_w, pad_h)


def _xywh_to_xyxy(boxes: np.ndarray) -> np.ndarray:
    """Convert [cx, cy, w, h] boxes to [x1, y1, x2, y2]."""
    out = np.empty_like(boxes)
    out[:, 0] = boxes[:, 0] - 0.5 * boxes[:, 2]
    out[:, 1] = boxes[:, 1] - 0.5 * boxes[:, 3]
    out[:, 2] = boxes[:, 0] + 0.5 * boxes[:, 2]
    out[:, 3] = boxes[:, 1] + 0.5 * boxes[:, 3]
    return out


class _TensorRTEngineRunner:
    """TensorRT 8.x FP16 inference wrapper using PyCUDA or libcudart ctypes fallback."""

    def __init__(self, engine_path: str):
        import tensorrt as trt

        self._use_pycuda = False
        self.cuda = None
        self._cudart = None

        try:
            import pycuda.autoinit  # noqa: F401
            import pycuda.driver as cuda

            self.cuda = cuda
            self._use_pycuda = True
        except ImportError:
            self._cudart = self._load_cudart()

        logger = trt.Logger(trt.Logger.WARNING)
        with open(engine_path, "rb") as f, trt.Runtime(logger) as runtime:
            self.engine = runtime.deserialize_cuda_engine(f.read())
        if self.engine is None:
            raise RuntimeError(f"Failed to deserialize TensorRT engine: {engine_path}")

        self.context = self.engine.create_execution_context()
        self.bindings: List[int] = []
        self.inputs = []
        self.outputs = []

        if self._use_pycuda:
            self.stream = self.cuda.Stream()
        else:
            import ctypes

            stream_ptr = ctypes.c_void_p()
            rc = self._cudart.cudaStreamCreate(ctypes.byref(stream_ptr))
            if rc != 0:
                raise RuntimeError(f"cudaStreamCreate failed with error {rc}")
            self.stream = stream_ptr

        for idx in range(self.engine.num_bindings):
            name = self.engine.get_binding_name(idx)
            shape = tuple(self.engine.get_binding_shape(idx))
            dtype = trt.nptype(self.engine.get_binding_dtype(idx))
            size = int(np.prod(shape))
            if self._use_pycuda:
                host_mem = self.cuda.pagelocked_empty(size, dtype)
                dev_mem = self.cuda.mem_alloc(host_mem.nbytes)
                dev_ptr = int(dev_mem)
            else:
                import ctypes

                host_mem = np.empty(size, dtype=dtype)
                dev_ptr_c = ctypes.c_void_p()
                rc = self._cudart.cudaMalloc(ctypes.byref(dev_ptr_c), ctypes.c_size_t(host_mem.nbytes))
                if rc != 0:
                    raise RuntimeError(f"cudaMalloc failed with error {rc}")
                dev_mem = dev_ptr_c
                dev_ptr = int(dev_ptr_c.value)

            self.bindings.append(dev_ptr)
            entry = {
                "name": name,
                "shape": shape,
                "dtype": dtype,
                "host": host_mem,
                "device": dev_mem,
            }
            if self.engine.binding_is_input(idx):
                self.inputs.append(entry)
            else:
                self.outputs.append(entry)

    @staticmethod
    def _load_cudart():
        import ctypes
        import ctypes.util

        candidates = [
            "/usr/local/cuda/lib64/libcudart.so",
            ctypes.util.find_library("cudart"),
            "libcudart.so.11.0",
            "libcudart.so",
        ]
        last_err = None
        for lib_name in candidates:
            if not lib_name:
                continue
            try:
                lib = ctypes.CDLL(lib_name)
                lib.cudaMalloc.argtypes = [ctypes.POINTER(ctypes.c_void_p), ctypes.c_size_t]
                lib.cudaFree.argtypes = [ctypes.c_void_p]
                lib.cudaStreamCreate.argtypes = [ctypes.POINTER(ctypes.c_void_p)]
                lib.cudaStreamDestroy.argtypes = [ctypes.c_void_p]
                lib.cudaStreamSynchronize.argtypes = [ctypes.c_void_p]
                lib.cudaMemcpyAsync.argtypes = [
                    ctypes.c_void_p,
                    ctypes.c_void_p,
                    ctypes.c_size_t,
                    ctypes.c_int,
                    ctypes.c_void_p,
                ]
                return lib
            except OSError as exc:
                last_err = exc
        raise ImportError(f"Neither pycuda nor libcudart could be loaded: {last_err}")

    def __del__(self):
        if not getattr(self, "_use_pycuda", True) and getattr(self, "_cudart", None) is not None:
            for entry in getattr(self, "inputs", []) + getattr(self, "outputs", []):
                try:
                    self._cudart.cudaFree(entry["device"])
                except Exception:
                    pass
            if getattr(self, "stream", None) is not None:
                try:
                    self._cudart.cudaStreamDestroy(self.stream)
                except Exception:
                    pass

    def infer(self, inp: np.ndarray) -> np.ndarray:
        inp_entry = self.inputs[0]
        np.copyto(inp_entry["host"], inp.astype(inp_entry["dtype"], copy=False).ravel())
        out_entry = self.outputs[0]

        if self._use_pycuda:
            self.cuda.memcpy_htod_async(inp_entry["device"], inp_entry["host"], self.stream)
            self.context.execute_async_v2(bindings=self.bindings, stream_handle=self.stream.handle)
            self.cuda.memcpy_dtoh_async(out_entry["host"], out_entry["device"], self.stream)
            self.stream.synchronize()
        else:
            import ctypes

            # cudaMemcpyHostToDevice = 1, cudaMemcpyDeviceToHost = 2
            self._cudart.cudaMemcpyAsync(
                inp_entry["device"],
                inp_entry["host"].ctypes.data_as(ctypes.c_void_p),
                ctypes.c_size_t(inp_entry["host"].nbytes),
                1,
                self.stream,
            )
            self.context.execute_async_v2(bindings=self.bindings, stream_handle=int(self.stream.value))
            self._cudart.cudaMemcpyAsync(
                out_entry["host"].ctypes.data_as(ctypes.c_void_p),
                out_entry["device"],
                ctypes.c_size_t(out_entry["host"].nbytes),
                2,
                self.stream,
            )
            self._cudart.cudaStreamSynchronize(self.stream)

        return out_entry["host"].reshape(out_entry["shape"]).copy()


class YoloPersonDetector:
    """YOLOv8/v11 person detector using TensorRT (.engine) or ONNX Runtime (.onnx)."""

    def __init__(
        self,
        model_path: Optional[str] = None,
        input_size: int = 640,
        conf_thresh: float = 0.15,
        iou_thresh: float = 0.45,
        person_class_id: int = 0,
        preferred_providers: Optional[Sequence[str]] = None,
    ):
        self.model_path = model_path
        self.input_size = int(input_size)
        self.conf_thresh = float(conf_thresh)
        self.iou_thresh = float(iou_thresh)
        self.person_class_id = int(person_class_id)
        self.backend = "none"
        self.provider_used = "none"
        self._ort_session = None
        self._ort_input_name = None
        self._trt_runner = None

        if model_path is not None:
            self._load_model(model_path, preferred_providers)

    def _load_model(
        self,
        model_path: str,
        preferred_providers: Optional[Sequence[str]] = None,
    ) -> None:
        if not os.path.isfile(model_path):
            raise FileNotFoundError(f"YOLO model file not found: {model_path}")

        ext = os.path.splitext(model_path)[1].lower()
        if ext == ".engine":
            try:
                self._trt_runner = _TensorRTEngineRunner(model_path)
                self.backend = "tensorrt"
                self.provider_used = "TensorRT_FP16"
                return
            except ImportError as exc:
                raise RuntimeError(
                    "TensorRT .engine requires tensorrt + pycuda. "
                    "Either install pycuda or pass the .onnx model (ONNX Runtime TensorRT/CUDA)."
                ) from exc

        if ext == ".onnx":
            import onnxruntime as ort

            available = ort.get_available_providers()
            order = list(
                preferred_providers
                or ["TensorrtExecutionProvider", "CUDAExecutionProvider", "CPUExecutionProvider"]
            )
            providers = [p for p in order if p in available]
            if not providers:
                providers = available
            self._ort_session = ort.InferenceSession(model_path, providers=providers)
            self._ort_input_name = self._ort_session.get_inputs()[0].name
            self.backend = "onnxruntime"
            self.provider_used = self._ort_session.get_providers()[0]
            return

        raise ValueError(f"Unsupported model extension '{ext}' (expected .onnx or .engine)")

    def preprocess(self, bgr_image: np.ndarray) -> Tuple[np.ndarray, float, Tuple[float, float]]:
        """Preprocess BGR image into NCHW float32 tensor in [0, 1]."""
        padded, ratio, pad = letterbox(bgr_image, (self.input_size, self.input_size))
        rgb = cv2.cvtColor(padded, cv2.COLOR_BGR2RGB)
        blob = np.transpose(rgb, (2, 0, 1)).astype(np.float32) / 255.0
        return np.ascontiguousarray(blob[None, ...]), ratio, pad

    def postprocess(
        self,
        raw_output: np.ndarray,
        orig_shape: Tuple[int, int],
        ratio: float,
        pad: Tuple[float, float],
        conf_thresh: Optional[float] = None,
    ) -> np.ndarray:
        """Decode YOLOv8/v11 raw output into (M, 5) [x1, y1, x2, y2, score] in orig pixels."""
        thresh = self.conf_thresh if conf_thresh is None else float(conf_thresh)
        arr = np.asarray(raw_output)
        if arr.ndim == 3:
            arr = arr[0]
        if arr.ndim != 2:
            raise ValueError(f"Unexpected YOLO output shape: {raw_output.shape}")

        # Normalize to shape (N, 4 + num_classes); YOLOv8/v11 COCO uses 84 channels.
        if arr.shape[1] in (84, 85) and arr.shape[0] not in (84, 85):
            preds = arr
        elif arr.shape[0] in (84, 85) and arr.shape[1] not in (84, 85):
            preds = arr.T
        elif arr.shape[0] < arr.shape[1] and arr.shape[0] <= 128:
            preds = arr.T
        else:
            preds = arr

        cls_col = 4 + self.person_class_id
        if preds.shape[1] <= cls_col:
            return np.empty((0, 5), dtype=np.float32)

        scores = preds[:, cls_col]
        mask = scores >= thresh
        if not np.any(mask):
            return np.empty((0, 5), dtype=np.float32)

        filtered_boxes = preds[mask, :4]
        filtered_scores = scores[mask].astype(np.float32)

        xyxy = _xywh_to_xyxy(filtered_boxes)
        # cv2.dnn.NMSBoxes expects [x, y, w, h]
        xywh_tl = np.column_stack(
            [xyxy[:, 0], xyxy[:, 1], xyxy[:, 2] - xyxy[:, 0], xyxy[:, 3] - xyxy[:, 1]]
        )
        indices = cv2.dnn.NMSBoxes(
            xywh_tl.tolist(),
            filtered_scores.tolist(),
            thresh,
            self.iou_thresh,
        )
        if len(indices) == 0:
            return np.empty((0, 5), dtype=np.float32)
        keep = np.asarray(indices).reshape(-1)

        kept_boxes = xyxy[keep].copy()
        kept_scores = filtered_scores[keep]

        # Undo letterbox padding and scaling back to original image pixels
        pad_w, pad_h = pad
        kept_boxes[:, [0, 2]] = (kept_boxes[:, [0, 2]] - pad_w) / ratio
        kept_boxes[:, [1, 3]] = (kept_boxes[:, [1, 3]] - pad_h) / ratio

        orig_h, orig_w = int(orig_shape[0]), int(orig_shape[1])
        kept_boxes[:, [0, 2]] = np.clip(kept_boxes[:, [0, 2]], 0.0, float(orig_w - 1))
        kept_boxes[:, [1, 3]] = np.clip(kept_boxes[:, [1, 3]], 0.0, float(orig_h - 1))

        valid = (kept_boxes[:, 2] > kept_boxes[:, 0] + 1.0) & (
            kept_boxes[:, 3] > kept_boxes[:, 1] + 1.0
        )
        if not np.any(valid):
            return np.empty((0, 5), dtype=np.float32)

        return np.column_stack([kept_boxes[valid], kept_scores[valid]]).astype(np.float32)

    def detect(self, bgr_image: np.ndarray, conf_thresh: Optional[float] = None) -> np.ndarray:
        """Run end-to-end person detection on a BGR image."""
        if bgr_image is None or bgr_image.size == 0:
            return np.empty((0, 5), dtype=np.float32)
        if self._trt_runner is None and self._ort_session is None:
            raise RuntimeError("Detector model is not loaded")

        blob, ratio, pad = self.preprocess(bgr_image)
        if self._trt_runner is not None:
            raw = self._trt_runner.infer(blob)
        else:
            raw = self._ort_session.run(None, {self._ort_input_name: blob})[0]
        return self.postprocess(raw, bgr_image.shape[:2], ratio, pad, conf_thresh=conf_thresh)
