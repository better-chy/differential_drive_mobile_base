"""Unit tests for YOLO11 letterbox preprocessing, decoding, and NMS."""

import numpy as np

from person_follower.detector import decode_yolo_output, letterbox_bgr


def test_letterbox_shape_and_scale():
    img = np.zeros((480, 848, 3), dtype=np.uint8)
    blob, ratio, pad = letterbox_bgr(img, input_size=640)
    assert blob.shape == (1, 3, 640, 640)
    assert blob.dtype == np.float32
    assert abs(ratio - (640.0 / 848.0)) < 1e-5
    assert pad[0] == 0.0
    assert pad[1] > 100.0  # Vertical padding for 848x480 landscape image


def test_decode_yolo11_standard_layout_and_nms():
    orig_h, orig_w = 480, 848
    img = np.zeros((orig_h, orig_w, 3), dtype=np.uint8)
    _, ratio, pad = letterbox_bgr(img, input_size=640)

    # Simulate standard YOLO11 output (1, 84, 8400)
    raw = np.zeros((1, 84, 8400), dtype=np.float32)

    # Detection 0: strong person centered at (424, 240), size (160, 320) in original image
    cx_lb = 424.0 * ratio + pad[0]
    cy_lb = 240.0 * ratio + pad[1]
    w_lb = 160.0 * ratio
    h_lb = 320.0 * ratio
    raw[0, 0:4, 0] = [cx_lb, cy_lb, w_lb, h_lb]
    raw[0, 4 + 0, 0] = 0.92  # class 0 = person

    # Detection 1: overlapping duplicate person with lower confidence -> should be suppressed by NMS
    raw[0, 0:4, 1] = [cx_lb + 4.0, cy_lb + 4.0, w_lb, h_lb]
    raw[0, 4 + 0, 1] = 0.75

    # Detection 2: non-person class (e.g. class 2 = car) -> should be filtered out
    raw[0, 0:4, 2] = [120.0, 320.0, 100.0, 180.0]
    raw[0, 4 + 2, 2] = 0.95

    # Detection 3: person too small (< min_box_height_px=60) -> should be filtered out
    raw[0, 0:4, 3] = [100.0, 320.0, 20.0 * ratio, 30.0 * ratio]
    raw[0, 4 + 0, 3] = 0.88

    # Detection 4: distinct second person on the left
    cx2_lb = 150.0 * ratio + pad[0]
    cy2_lb = 240.0 * ratio + pad[1]
    raw[0, 0:4, 4] = [cx2_lb, cy2_lb, 120.0 * ratio, 260.0 * ratio]
    raw[0, 4 + 0, 4] = 0.81

    dets = decode_yolo_output(
        raw_output=raw,
        orig_shape=(orig_h, orig_w),
        ratio=ratio,
        pad=pad,
        target_class_ids=(0,),
        conf_threshold=0.40,
        nms_iou_threshold=0.45,
        min_box_height_px=60,
    )

    assert len(dets) == 2
    assert abs(dets[0].confidence - 0.92) < 1e-4
    assert abs(dets[0].cx - 424.0) < 2.0
    assert abs(dets[0].cy - 240.0) < 2.0
    assert abs(dets[1].confidence - 0.81) < 1e-4
    assert abs(dets[1].cx - 150.0) < 2.0


def test_decode_yolo11_transposed_layout():
    raw = np.zeros((1, 8400, 84), dtype=np.float32)
    raw[0, 0, 0:4] = [320.0, 320.0, 120.0, 240.0]
    raw[0, 0, 4] = 0.85
    dets = decode_yolo_output(
        raw_output=raw,
        orig_shape=(640, 640),
        ratio=1.0,
        pad=(0.0, 0.0),
        target_class_ids=(0,),
        conf_threshold=0.5,
    )
    assert len(dets) == 1
    assert abs(dets[0].width - 120.0) < 1e-3
    assert abs(dets[0].height - 240.0) < 1e-3


def test_decode_yolo11_single_class_custom_back_model():
    raw = np.zeros((1, 5, 8400), dtype=np.float32)
    raw[0, 0:4, 42] = [300.0, 300.0, 140.0, 280.0]
    raw[0, 4, 42] = 0.91
    dets = decode_yolo_output(
        raw_output=raw,
        orig_shape=(640, 640),
        ratio=1.0,
        pad=(0.0, 0.0),
        target_class_ids=(0,),
        conf_threshold=0.5,
    )
    assert len(dets) == 1
    assert dets[0].class_id == 0
    assert abs(dets[0].confidence - 0.91) < 1e-4
