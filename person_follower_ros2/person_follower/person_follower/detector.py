"""Multi-backend YOLO11 / YOLOv8 person detector for Jetson AGX Xavier and PC.

Supports:
  - tensorrt:    Native JetPack TensorRT 8.5+ (.engine/.plan) via ctypes libcudart
                 (zero PyTorch/PyCUDA dependency inside ROS 2 Foxy Python 3.8!)
  - ultralytics: Ultralytics YOLO (.pt/.onnx/.engine)
  - onnxruntime: ONNX Runtime (.onnx)
  - opencv_dnn:  OpenCV DNN fallback (.onnx)
"""

import ctypes
import os
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np

from person_follower.types import Detection


def letterbox_bgr(
    bgr_image: np.ndarray,
    input_size: int = 640,
    pad_value: int = 114,
) -> Tuple[np.ndarray, float, Tuple[float, float]]:
    """Resize BGR image with unchanged aspect ratio and pad to square input_size.

    Returns:
      blob: float32 contiguous array of shape (1, 3, input_size, input_size) in RGB [0, 1]
      ratio: scale factor applied to the original image
      pad: (pad_x, pad_y) applied on top-left
    """
    orig_h, orig_w = bgr_image.shape[:2]
    ratio = min(float(input_size) / float(orig_w), float(input_size) / float(orig_h))
    new_w = int(round(orig_w * ratio))
    new_h = int(round(orig_h * ratio))

    if new_w != orig_w or new_h != orig_h:
        resized = cv2.resize(bgr_image, (new_w, new_h), interpolation=cv2.INTER_LINEAR)
    else:
        resized = bgr_image

    dw = float(input_size - new_w) * 0.5
    dh = float(input_size - new_h) * 0.5
    top = int(round(dh - 0.1))
    bottom = int(round(dh + 0.1))
    left = int(round(dw - 0.1))
    right = int(round(dw + 0.1))

    padded = cv2.copyMakeBorder(
        resized, top, bottom, left, right, cv2.BORDER_CONSTANT, value=(pad_value, pad_value, pad_value)
    )
    # Ensure exact target dimensions in case of rounding.
    if padded.shape[0] != input_size or padded.shape[1] != input_size:
        padded = cv2.resize(padded, (input_size, input_size), interpolation=cv2.INTER_LINEAR)

    rgb = cv2.cvtColor(padded, cv2.COLOR_BGR2RGB)
    blob = np.transpose(rgb, (2, 0, 1)).astype(np.float32) * (1.0 / 255.0)
    blob = np.ascontiguousarray(blob[None, :, :, :])
    return blob, ratio, (float(left), float(top))


def nms_boxes(boxes: np.ndarray, scores: np.ndarray, iou_threshold: float) -> List[int]:
    """Pure-NumPy greedy Non-Maximum Suppression on xyxy boxes."""
    if boxes.shape[0] == 0:
        return []

    x1 = boxes[:, 0]
    y1 = boxes[:, 1]
    x2 = boxes[:, 2]
    y2 = boxes[:, 3]
    areas = np.maximum(0.0, x2 - x1) * np.maximum(0.0, y2 - y1)
    order = scores.argsort()[::-1]

    keep: List[int] = []
    while order.size > 0:
        i = int(order[0])
        keep.append(i)
        if order.size == 1:
            break
        rest = order[1:]
        xx1 = np.maximum(x1[i], x1[rest])
        yy1 = np.maximum(y1[i], y1[rest])
        xx2 = np.minimum(x2[i], x2[rest])
        yy2 = np.minimum(y2[i], y2[rest])
        inter = np.maximum(0.0, xx2 - xx1) * np.maximum(0.0, yy2 - yy1)
        union = areas[i] + areas[rest] - inter
        safe_union = np.where(union > 1e-6, union, 1.0)
        iou = np.where(union > 1e-6, inter / safe_union, 0.0)
        order = rest[iou <= iou_threshold]
    return keep


def decode_yolo_output(
    raw_output: np.ndarray,
    orig_shape: Tuple[int, int],
    ratio: float,
    pad: Tuple[float, float],
    target_class_ids: Sequence[int] = (0,),
    conf_threshold: float = 0.40,
    nms_iou_threshold: float = 0.45,
    min_box_height_px: int = 50,
) -> List[Detection]:
    """Decode Ultralytics YOLO11 / YOLOv8 output tensor into Detection objects.

    Supports both (1, 4 + num_classes, N) and (1, N, 4 + num_classes) layouts.
    """
    pred = np.asarray(raw_output)
    if pred.ndim == 3:
        pred = pred[0]
    if pred.ndim != 2:
        raise ValueError('Unexpected YOLO output shape: %s' % (raw_output.shape,))

    # Standard Ultralytics ONNX layout is (4 + nc, 8400), where rows << cols.
    if pred.shape[0] < pred.shape[1]:
        pred = pred.T  # -> (N, 4 + nc)

    if pred.shape[1] < 5:
        return []

    boxes_xywh = pred[:, :4]
    class_scores = pred[:, 4:]
    num_classes = class_scores.shape[1]

    valid_classes = [int(c) for c in target_class_ids if 0 <= int(c) < num_classes]
    if not valid_classes:
        return []

    sub_scores = class_scores[:, valid_classes]
    best_local_idx = np.argmax(sub_scores, axis=1)
    best_scores = sub_scores[np.arange(sub_scores.shape[0]), best_local_idx]

    mask = best_scores >= float(conf_threshold)
    if not np.any(mask):
        return []

    boxes_xywh = boxes_xywh[mask]
    best_scores = best_scores[mask]
    best_class_ids = np.array(valid_classes, dtype=np.int32)[best_local_idx[mask]]

    # Convert cx, cy, w, h -> x1, y1, x2, y2 in letterboxed space, then map back.
    half_w = boxes_xywh[:, 2] * 0.5
    half_h = boxes_xywh[:, 3] * 0.5
    x1 = (boxes_xywh[:, 0] - half_w - pad[0]) / ratio
    y1 = (boxes_xywh[:, 1] - half_h - pad[1]) / ratio
    x2 = (boxes_xywh[:, 0] + half_w - pad[0]) / ratio
    y2 = (boxes_xywh[:, 1] + half_h - pad[1]) / ratio

    orig_h, orig_w = int(orig_shape[0]), int(orig_shape[1])
    x1 = np.clip(x1, 0.0, float(orig_w))
    y1 = np.clip(y1, 0.0, float(orig_h))
    x2 = np.clip(x2, 0.0, float(orig_w))
    y2 = np.clip(y2, 0.0, float(orig_h))

    boxes_xyxy = np.stack([x1, y1, x2, y2], axis=1)
    keep = nms_boxes(boxes_xyxy, best_scores, float(nms_iou_threshold))

    detections: List[Detection] = []
    for idx in keep:
        bx1, by1, bx2, by2 = boxes_xyxy[idx]
        if (by2 - by1) < float(min_box_height_px) or (bx2 - bx1) < 12.0:
            continue
        detections.append(
            Detection(
                x1=float(bx1),
                y1=float(by1),
                x2=float(bx2),
                y2=float(by2),
                confidence=float(best_scores[idx]),
                class_id=int(best_class_ids[idx]),
            )
        )
    return detections


class _CudaRuntime:
    """Minimal ctypes binding to libcudart.so so TensorRT runs without PyCUDA."""

    MEMCPY_HOST_TO_DEVICE = 1
    MEMCPY_DEVICE_TO_HOST = 2

    def __init__(self) -> None:
        lib = None
        # 优先加载与 TensorRT 8.5 匹配的 CUDA 11 运行时；Jetson 上 /usr/local/cuda 可能
        # 指向 CUDA 12，直接用 'libcudart.so' 会命中 12.x，导致 cudaStreamCreate 报错 3。
        for name in (
            '/usr/local/cuda-11.4/targets/aarch64-linux/lib/libcudart.so.11.0',
            'libcudart.so.11.0',
            'libcudart.so',
            'libcudart.so.12',
            'cudart64_110.dll',
        ):
            try:
                lib = ctypes.CDLL(name)
                break
            except OSError:
                continue
        if lib is None:
            raise RuntimeError('Could not load libcudart shared library for TensorRT backend.')
        self._lib = lib
        self._lib.cudaMalloc.argtypes = [ctypes.POINTER(ctypes.c_void_p), ctypes.c_size_t]
        self._lib.cudaMalloc.restype = ctypes.c_int
        self._lib.cudaFree.argtypes = [ctypes.c_void_p]
        self._lib.cudaFree.restype = ctypes.c_int
        self._lib.cudaMemcpyAsync.argtypes = [
            ctypes.c_void_p,
            ctypes.c_void_p,
            ctypes.c_size_t,
            ctypes.c_int,
            ctypes.c_void_p,
        ]
        self._lib.cudaMemcpyAsync.restype = ctypes.c_int
        self._lib.cudaStreamCreate.argtypes = [ctypes.POINTER(ctypes.c_void_p)]
        self._lib.cudaStreamCreate.restype = ctypes.c_int
        self._lib.cudaStreamSynchronize.argtypes = [ctypes.c_void_p]
        self._lib.cudaStreamSynchronize.restype = ctypes.c_int
        self._lib.cudaStreamDestroy.argtypes = [ctypes.c_void_p]
        self._lib.cudaStreamDestroy.restype = ctypes.c_int

    def _check(self, err: int, op: str) -> None:
        if err != 0:
            raise RuntimeError('CUDA runtime error %d in %s' % (err, op))

    def malloc(self, nbytes: int) -> ctypes.c_void_p:
        ptr = ctypes.c_void_p()
        self._check(self._lib.cudaMalloc(ctypes.byref(ptr), ctypes.c_size_t(nbytes)), 'cudaMalloc')
        return ptr

    def free(self, ptr: ctypes.c_void_p) -> None:
        if ptr and ptr.value:
            self._lib.cudaFree(ptr)

    def create_stream(self) -> ctypes.c_void_p:
        stream = ctypes.c_void_p()
        self._check(self._lib.cudaStreamCreate(ctypes.byref(stream)), 'cudaStreamCreate')
        return stream

    def sync_stream(self, stream: ctypes.c_void_p) -> None:
        self._check(self._lib.cudaStreamSynchronize(stream), 'cudaStreamSynchronize')

    def destroy_stream(self, stream: ctypes.c_void_p) -> None:
        if stream and stream.value:
            self._lib.cudaStreamDestroy(stream)

    def memcpy_h2d_async(self, dst_dev: ctypes.c_void_p, src_host: np.ndarray, stream: ctypes.c_void_p) -> None:
        self._check(
            self._lib.cudaMemcpyAsync(
                dst_dev,
                ctypes.c_void_p(src_host.ctypes.data),
                ctypes.c_size_t(src_host.nbytes),
                self.MEMCPY_HOST_TO_DEVICE,
                stream,
            ),
            'cudaMemcpyAsync(H2D)',
        )

    def memcpy_d2h_async(self, dst_host: np.ndarray, src_dev: ctypes.c_void_p, stream: ctypes.c_void_p) -> None:
        self._check(
            self._lib.cudaMemcpyAsync(
                ctypes.c_void_p(dst_host.ctypes.data),
                src_dev,
                ctypes.c_size_t(dst_host.nbytes),
                self.MEMCPY_DEVICE_TO_HOST,
                stream,
            ),
            'cudaMemcpyAsync(D2H)',
        )


class _TensorRTBackend:
    """Native TensorRT 8.x / 10.x runner for compiled YOLO11 .engine files."""

    def __init__(self, engine_path: str) -> None:
        import tensorrt as trt

        self._trt = trt
        self._cuda = _CudaRuntime()
        self._logger = trt.Logger(trt.Logger.WARNING)
        with open(engine_path, 'rb') as f:
            engine_bytes = f.read()
        self._runtime = trt.Runtime(self._logger)
        self._engine = self._runtime.deserialize_cuda_engine(engine_bytes)
        if self._engine is None:
            raise RuntimeError('Failed to deserialize TensorRT engine: %s' % engine_path)
        self._context = self._engine.create_execution_context()
        self._stream = self._cuda.create_stream()

        self._use_v3 = hasattr(self._context, 'execute_async_v3') and hasattr(self._engine, 'num_io_tensors')
        self._input_name: Optional[str] = None
        self._output_name: Optional[str] = None
        self._bindings: List[int] = []
        self._dev_ptrs: List[ctypes.c_void_p] = []

        if self._use_v3:
            self._setup_v3()
        else:
            self._setup_v2()

    def _setup_v2(self) -> None:
        trt = self._trt
        self._bindings = [0] * self._engine.num_bindings
        for idx in range(self._engine.num_bindings):
            shape = tuple(self._engine.get_binding_shape(idx))
            dtype = np.dtype(trt.nptype(self._engine.get_binding_dtype(idx)))
            size_bytes = int(np.prod(shape)) * dtype.itemsize
            dev_ptr = self._cuda.malloc(size_bytes)
            self._dev_ptrs.append(dev_ptr)
            self._bindings[idx] = int(dev_ptr.value)
            if self._engine.binding_is_input(idx):
                self._in_dev = dev_ptr
                self._in_shape = shape
                self._in_dtype = dtype
            else:
                self._out_dev = dev_ptr
                self._out_host = np.empty(shape, dtype=dtype)

    def _setup_v3(self) -> None:
        trt = self._trt
        for idx in range(self._engine.num_io_tensors):
            name = self._engine.get_tensor_name(idx)
            mode = self._engine.get_tensor_mode(name)
            shape = tuple(self._engine.get_tensor_shape(name))
            dtype = np.dtype(trt.nptype(self._engine.get_tensor_dtype(name)))
            size_bytes = int(np.prod(shape)) * dtype.itemsize
            dev_ptr = self._cuda.malloc(size_bytes)
            self._dev_ptrs.append(dev_ptr)
            self._context.set_tensor_address(name, int(dev_ptr.value))
            if mode == trt.TensorIOMode.INPUT:
                self._input_name = name
                self._in_dev = dev_ptr
                self._in_shape = shape
                self._in_dtype = dtype
            else:
                self._output_name = name
                self._out_dev = dev_ptr
                self._out_host = np.empty(shape, dtype=dtype)

    def infer(self, blob: np.ndarray) -> np.ndarray:
        host_in = np.ascontiguousarray(blob, dtype=self._in_dtype)
        self._cuda.memcpy_h2d_async(self._in_dev, host_in, self._stream)
        if self._use_v3:
            self._context.execute_async_v3(int(self._stream.value))
        else:
            self._context.execute_async_v2(self._bindings, int(self._stream.value))
        self._cuda.memcpy_d2h_async(self._out_host, self._out_dev, self._stream)
        self._cuda.sync_stream(self._stream)
        return self._out_host.astype(np.float32, copy=False)

    def close(self) -> None:
        for ptr in self._dev_ptrs:
            self._cuda.free(ptr)
        self._dev_ptrs.clear()
        if getattr(self, '_stream', None) is not None:
            self._cuda.destroy_stream(self._stream)
            self._stream = None

    def __del__(self) -> None:
        try:
            self.close()
        except Exception:
            pass


class _OnnxRuntimeBackend:
    def __init__(self, onnx_path: str) -> None:
        import onnxruntime as ort

        providers = ort.get_available_providers()
        preferred = [p for p in ('CUDAExecutionProvider', 'CPUExecutionProvider') if p in providers]
        self._session = ort.InferenceSession(onnx_path, providers=preferred or providers)
        self._input_name = self._session.get_inputs()[0].name

    def infer(self, blob: np.ndarray) -> np.ndarray:
        outputs = self._session.run(None, {self._input_name: blob})
        return np.asarray(outputs[0], dtype=np.float32)


class _OpenCvDnnBackend:
    def __init__(self, onnx_path: str) -> None:
        self._net = cv2.dnn.readNetFromONNX(onnx_path)

    def infer(self, blob: np.ndarray) -> np.ndarray:
        self._net.setInput(blob)
        return np.asarray(self._net.forward(), dtype=np.float32)


class _UltralyticsBackend:
    def __init__(
        self,
        model_path: str,
        input_size: int,
        target_class_ids: Sequence[int],
        conf_threshold: float,
        nms_iou_threshold: float,
        min_box_height_px: int,
    ) -> None:
        from ultralytics import YOLO

        self._model = YOLO(model_path, task='detect')
        self._input_size = int(input_size)
        self._target_class_ids = [int(c) for c in target_class_ids]
        self._conf = float(conf_threshold)
        self._iou = float(nms_iou_threshold)
        self._min_h = int(min_box_height_px)

    def detect(self, bgr_image: np.ndarray) -> List[Detection]:
        results = self._model.predict(
            source=bgr_image,
            imgsz=self._input_size,
            conf=self._conf,
            iou=self._iou,
            classes=self._target_class_ids,
            verbose=False,
        )
        detections: List[Detection] = []
        if not results:
            return detections
        boxes = results[0].boxes
        if boxes is None or len(boxes) == 0:
            return detections
        xyxy = boxes.xyxy.cpu().numpy()
        confs = boxes.conf.cpu().numpy()
        clss = boxes.cls.cpu().numpy()
        for box, conf, cls_id in zip(xyxy, confs, clss):
            x1, y1, x2, y2 = [float(v) for v in box]
            if (y2 - y1) < float(self._min_h) or (x2 - x1) < 12.0:
                continue
            detections.append(
                Detection(
                    x1=x1,
                    y1=y1,
                    x2=x2,
                    y2=y2,
                    confidence=float(conf),
                    class_id=int(cls_id),
                )
            )
        return detections


class YoloPersonDetector:
    """Unified YOLO11/YOLOv8 person detector with pluggable runtime backends."""

    def __init__(
        self,
        model_path: str,
        backend: str = 'auto',
        input_size: int = 640,
        target_class_ids: Sequence[int] = (0,),
        conf_threshold: float = 0.40,
        nms_iou_threshold: float = 0.45,
        min_box_height_px: int = 60,
    ) -> None:
        if not model_path or not os.path.isfile(model_path):
            raise FileNotFoundError('YOLO model file not found: %s' % model_path)

        self.model_path = model_path
        self.input_size = int(input_size)
        self.target_class_ids = tuple(int(c) for c in target_class_ids)
        self.conf_threshold = float(conf_threshold)
        self.nms_iou_threshold = float(nms_iou_threshold)
        self.min_box_height_px = int(min_box_height_px)
        self.active_backend = ''
        self._runner = None
        self._ultralytics: Optional[_UltralyticsBackend] = None

        self._init_backend(backend.lower().strip())

    def _init_backend(self, backend: str) -> None:
        ext = os.path.splitext(self.model_path)[1].lower()
        errors: List[str] = []

        if backend == 'auto':
            if ext in ('.engine', '.plan', '.trt'):
                candidates = ['tensorrt', 'ultralytics']
            elif ext == '.onnx':
                candidates = ['onnxruntime', 'opencv_dnn', 'ultralytics']
            else:
                candidates = ['ultralytics']
        else:
            candidates = [backend]

        for name in candidates:
            try:
                if name == 'tensorrt':
                    self._runner = _TensorRTBackend(self.model_path)
                elif name == 'onnxruntime':
                    self._runner = _OnnxRuntimeBackend(self.model_path)
                elif name == 'opencv_dnn':
                    self._runner = _OpenCvDnnBackend(self.model_path)
                elif name == 'ultralytics':
                    self._ultralytics = _UltralyticsBackend(
                        model_path=self.model_path,
                        input_size=self.input_size,
                        target_class_ids=self.target_class_ids,
                        conf_threshold=self.conf_threshold,
                        nms_iou_threshold=self.nms_iou_threshold,
                        min_box_height_px=self.min_box_height_px,
                    )
                else:
                    raise ValueError('Unsupported detector backend: %s' % name)
                self.active_backend = name
                return
            except Exception as exc:
                errors.append('%s: %s' % (name, exc))

        raise RuntimeError(
            'Failed to initialize any detector backend for %s (%s)'
            % (self.model_path, '; '.join(errors))
        )

    def detect(self, bgr_image: np.ndarray) -> List[Detection]:
        """Run person detection on a BGR image."""
        if bgr_image is None or bgr_image.size == 0:
            return []
        if self._ultralytics is not None:
            return self._ultralytics.detect(bgr_image)

        blob, ratio, pad = letterbox_bgr(bgr_image, self.input_size)
        raw_out = self._runner.infer(blob)
        return decode_yolo_output(
            raw_output=raw_out,
            orig_shape=bgr_image.shape[:2],
            ratio=ratio,
            pad=pad,
            target_class_ids=self.target_class_ids,
            conf_threshold=self.conf_threshold,
            nms_iou_threshold=self.nms_iou_threshold,
            min_box_height_px=self.min_box_height_px,
        )

    def close(self) -> None:
        if self._runner is not None and hasattr(self._runner, 'close'):
            self._runner.close()
