"""Unit tests for Gemini 305 torso depth + online-calibrated monocular fallback."""

import math
import numpy as np

from person_follower.distance_estimator import DistanceEstimator, compute_bearing_rad
from person_follower.types import CameraIntrinsics, Detection, DistanceSource


def _make_intrinsics() -> CameraIntrinsics:
    return CameraIntrinsics.from_fov(848, 480, hfov_deg=94.0, vfov_deg=68.0)


def test_bearing_sign_rep103():
    intr = _make_intrinsics()
    left_person = Detection(100, 80, 240, 420, 0.9)
    right_person = Detection(600, 80, 740, 420, 0.9)
    center_person = Detection(364, 80, 484, 420, 0.9)

    assert compute_bearing_rad(left_person, intr) > 0.2   # +left
    assert compute_bearing_rad(right_person, intr) < -0.2  # -right
    assert abs(compute_bearing_rad(center_person, intr)) < 1e-3


def test_torso_depth_ignores_far_background_leakage():
    intr = _make_intrinsics()
    est = DistanceEstimator(max_reliable_depth_m=2.0)

    det = Detection(340, 60, 500, 440, 0.95)
    depth = np.full((480, 848), 5.0, dtype=np.float32)  # far background (>2m ignored)
    # Fill torso ROI mostly with 1.20 m person, plus some 1.90 m background bleed on edges
    depth[130:300, 380:460] = 1.20
    depth[130:300, 445:460] = 1.90

    res = est.update_locked_target(det, depth, intr)
    assert res.source == DistanceSource.DEPTH
    assert res.distance_m is not None
    assert abs(res.distance_m - 1.20) < 0.08


def test_online_calibration_and_monocular_fallback():
    intr = _make_intrinsics()
    est = DistanceEstimator(
        max_reliable_depth_m=1.8,
        assumed_person_height_m=1.70,
        distance_ema_alpha=1.0,  # disable EMA lag to inspect raw fusion accuracy
    )

    # Actual person height is 1.50 m (shorter than 1.70 m default).
    # At 1.0 m, pixel height = fy * 1.50 / 1.0.
    true_h = 1.50
    px_h_1m = intr.fy * true_h / 1.0
    det_1m = Detection(360, 240 - px_h_1m * 0.5, 488, 240 + px_h_1m * 0.5, 0.95)
    # Clamp inside image so not clipped
    if det_1m.y1 < 12 or det_1m.y2 > 468:
        # Use 1.5 m so full body fits cleanly inside 480 px
        dist_cal = 1.5
        px_h = intr.fy * true_h / dist_cal
        det_cal = Detection(360, 240 - px_h * 0.5, 488, 240 + px_h * 0.5, 0.95)
    else:
        dist_cal = 1.0
        det_cal = det_1m

    depth_valid = np.full((480, 848), dist_cal, dtype=np.float32)
    for _ in range(5):
        r = est.update_locked_target(det_cal, depth_valid, intr)
        assert r.source == DistanceSource.DEPTH

    assert est.calibrated_height_m is not None
    assert abs(est.calibrated_height_m - true_h) < 0.05

    # Now person walks out to 2.6 m where Gemini 305 stereo depth drops out (NaN)
    px_h_far = intr.fy * true_h / 2.6
    det_far = Detection(380, 240 - px_h_far * 0.5, 468, 240 + px_h_far * 0.5, 0.9)
    depth_nan = np.full((480, 848), np.nan, dtype=np.float32)
    r_far = est.update_locked_target(det_far, depth_nan, intr)
    assert r_far.source == DistanceSource.MONO
    assert r_far.distance_m is not None
    assert abs(r_far.distance_m - 2.6) < 0.15


def test_front_obstacle_stop_detection():
    intr = _make_intrinsics()
    est = DistanceEstimator(
        enable_front_obstacle_stop=True,
        front_obstacle_stop_distance_m=0.50,
        front_obstacle_min_ratio=0.08,
    )
    depth = np.full((480, 848), 1.50, dtype=np.float32)
    # Place a close obstacle (0.35 m) right in front center
    depth[180:340, 350:500] = 0.35
    det = Detection(340, 60, 500, 440, 0.9)
    res = est.update_locked_target(det, depth, intr)
    assert res.obstacle_too_close is True
    assert res.obstacle_distance_m is not None
    assert res.obstacle_distance_m < 0.40
