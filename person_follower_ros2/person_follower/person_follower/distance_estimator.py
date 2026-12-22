"""Gemini 305 depth + monocular bbox distance fusion and front obstacle check."""

import math
from typing import Optional, Tuple

import numpy as np

from person_follower.types import (
    CameraIntrinsics,
    Detection,
    DistanceEstimate,
    DistanceSource,
)


def compute_bearing_rad(det: Detection, intrinsics: CameraIntrinsics) -> float:
    """Compute horizontal bearing in REP-103 convention (+left, -right)."""
    if intrinsics.fx <= 1e-6:
        return 0.0
    return float(math.atan2(intrinsics.cx - det.cx, intrinsics.fx))


class DistanceEstimator:
    """Fuses Orbbec Gemini 305 torso depth with online-calibrated monocular fallback."""

    def __init__(
        self,
        min_valid_depth_m: float = 0.15,
        max_reliable_depth_m: float = 2.00,
        min_depth_valid_ratio: float = 0.15,
        max_depth_iqr_m: float = 0.45,
        assumed_person_height_m: float = 1.70,
        assumed_person_width_m: float = 0.45,
        distance_ema_alpha: float = 0.35,
        bearing_ema_alpha: float = 0.40,
        enable_front_obstacle_stop: bool = True,
        front_obstacle_stop_distance_m: float = 0.50,
        front_obstacle_min_ratio: float = 0.08,
    ) -> None:
        self.min_valid_depth_m = float(min_valid_depth_m)
        self.max_reliable_depth_m = float(max_reliable_depth_m)
        self.min_depth_valid_ratio = float(min_depth_valid_ratio)
        self.max_depth_iqr_m = float(max_depth_iqr_m)
        self.assumed_person_height_m = float(assumed_person_height_m)
        self.assumed_person_width_m = float(assumed_person_width_m)
        self.distance_ema_alpha = float(np.clip(distance_ema_alpha, 0.05, 1.0))
        self.bearing_ema_alpha = float(np.clip(bearing_ema_alpha, 0.05, 1.0))
        self.enable_front_obstacle_stop = bool(enable_front_obstacle_stop)
        self.front_obstacle_stop_distance_m = float(front_obstacle_stop_distance_m)
        self.front_obstacle_min_ratio = float(front_obstacle_min_ratio)

        # Stateful filters & online person-specific scale calibration for the locked target.
        self._filtered_distance_m: Optional[float] = None
        self._filtered_bearing_rad: Optional[float] = None
        self._calibrated_height_m: Optional[float] = None
        self._calibrated_width_m: Optional[float] = None

    def reset_target_filter(self) -> None:
        """Reset locked-target EMA state and online monocular calibration."""
        self._filtered_distance_m = None
        self._filtered_bearing_rad = None
        self._calibrated_height_m = None
        self._calibrated_width_m = None

    @property
    def calibrated_height_m(self) -> Optional[float]:
        return self._calibrated_height_m

    def check_front_obstacle(self, depth_m: Optional[np.ndarray]) -> Tuple[bool, Optional[float]]:
        """Check central forward strip of depth image for very close obstacles."""
        if not self.enable_front_obstacle_stop or depth_m is None or depth_m.size == 0:
            return False, None

        h, w = depth_m.shape[:2]
        x1 = int(w * 0.32)
        x2 = int(w * 0.68)
        y1 = int(h * 0.30)
        y2 = int(h * 0.78)
        roi = depth_m[y1:y2, x1:x2]
        if roi.size == 0:
            return False, None

        valid = roi[np.isfinite(roi) & (roi >= self.min_valid_depth_m) & (roi <= self.max_reliable_depth_m)]
        if valid.size == 0:
            return False, None

        close_mask = valid <= self.front_obstacle_stop_distance_m
        close_ratio = float(np.count_nonzero(close_mask)) / float(roi.size)
        if close_ratio >= self.front_obstacle_min_ratio:
            obstacle_dist = float(np.percentile(valid[close_mask], 25))
            return True, obstacle_dist
        return False, None

    def _measure_torso_depth(
        self,
        det: Detection,
        depth_m: Optional[np.ndarray],
        color_shape: Tuple[int, int],
    ) -> Tuple[Optional[float], float]:
        """Extract robust torso depth (35th percentile) from aligned depth map."""
        if depth_m is None or depth_m.size == 0:
            return None, 0.0

        color_h, color_w = color_shape
        depth_h, depth_w = depth_m.shape[:2]
        sx = float(depth_w) / float(max(color_w, 1))
        sy = float(depth_h) / float(max(color_h, 1))

        # Torso core: central 50% width, 20%..60% height to avoid background between legs.
        rx1 = int(round((det.x1 + 0.25 * det.width) * sx))
        rx2 = int(round((det.x1 + 0.75 * det.width) * sx))
        ry1 = int(round((det.y1 + 0.20 * det.height) * sy))
        ry2 = int(round((det.y1 + 0.60 * det.height) * sy))

        rx1 = max(0, min(depth_w - 1, rx1))
        rx2 = max(rx1 + 1, min(depth_w, rx2))
        ry1 = max(0, min(depth_h - 1, ry1))
        ry2 = max(ry1 + 1, min(depth_h, ry2))

        roi = depth_m[ry1:ry2, rx1:rx2]
        if roi.size == 0:
            return None, 0.0

        valid = roi[
            np.isfinite(roi)
            & (roi >= self.min_valid_depth_m)
            & (roi <= self.max_reliable_depth_m)
        ]
        valid_ratio = float(valid.size) / float(roi.size)
        if valid.size < 12 or valid_ratio < self.min_depth_valid_ratio:
            return None, valid_ratio

        q25, q35, q75 = np.percentile(valid, [25, 35, 75])
        iqr = float(q75 - q25)
        if iqr > self.max_depth_iqr_m:
            # High dispersion indicates noisy far stereo or strong background bleed;
            # keep only lower cluster if tight enough, otherwise reject depth.
            lower = valid[valid <= float(q35) + 0.20]
            if lower.size < 12 or float(lower.size) / float(roi.size) < self.min_depth_valid_ratio:
                return None, valid_ratio
            return float(np.median(lower)), valid_ratio

        return float(q35), valid_ratio

    def _measure_monocular(
        self,
        det: Detection,
        intrinsics: CameraIntrinsics,
        use_calibrated: bool,
    ) -> Optional[float]:
        """Fallback distance estimate from bounding box geometry."""
        clipped_vertically = det.y1 <= 6.0 or det.y2 >= float(intrinsics.height - 6)
        clipped_horizontally = det.x1 <= 6.0 or det.x2 >= float(intrinsics.width - 6)

        height_ref = (
            self._calibrated_height_m
            if (use_calibrated and self._calibrated_height_m is not None)
            else self.assumed_person_height_m
        )
        width_ref = (
            self._calibrated_width_m
            if (use_calibrated and self._calibrated_width_m is not None)
            else self.assumed_person_width_m
        )

        if not clipped_vertically and det.height > 10.0:
            return float(np.clip(intrinsics.fy * height_ref / det.height, 0.30, 8.0))
        if not clipped_horizontally and det.width > 10.0:
            return float(np.clip(intrinsics.fx * width_ref / det.width, 0.30, 8.0))
        if det.height > 10.0:
            return float(np.clip(intrinsics.fy * height_ref / det.height, 0.30, 8.0))
        return None

    def measure_candidate(
        self,
        det: Detection,
        depth_m: Optional[np.ndarray],
        intrinsics: CameraIntrinsics,
    ) -> DistanceEstimate:
        """Stateless distance/bearing measurement for candidate selection."""
        bearing = compute_bearing_rad(det, intrinsics)
        depth_val, valid_ratio = self._measure_torso_depth(
            det, depth_m, (intrinsics.height, intrinsics.width)
        )
        if depth_val is not None:
            return DistanceEstimate(
                distance_m=depth_val,
                raw_distance_m=depth_val,
                bearing_rad=bearing,
                source=DistanceSource.DEPTH,
                depth_valid_ratio=valid_ratio,
            )

        mono_val = self._measure_monocular(det, intrinsics, use_calibrated=False)
        return DistanceEstimate(
            distance_m=mono_val,
            raw_distance_m=mono_val,
            bearing_rad=bearing,
            source=DistanceSource.MONO if mono_val is not None else DistanceSource.NONE,
            depth_valid_ratio=valid_ratio,
        )

    def update_locked_target(
        self,
        det: Detection,
        depth_m: Optional[np.ndarray],
        intrinsics: CameraIntrinsics,
    ) -> DistanceEstimate:
        """Estimate and smooth distance/bearing for the locked target, with online calibration."""
        raw_bearing = compute_bearing_rad(det, intrinsics)
        depth_val, valid_ratio = self._measure_torso_depth(
            det, depth_m, (intrinsics.height, intrinsics.width)
        )
        obstacle_close, obstacle_dist = self.check_front_obstacle(depth_m)

        source = DistanceSource.NONE
        raw_dist: Optional[float] = None

        if depth_val is not None:
            raw_dist = depth_val
            source = DistanceSource.DEPTH
            # Online calibrate person-specific monocular scale in Gemini 305 sweet spot.
            if 0.45 <= depth_val <= 1.55 and valid_ratio >= 0.30:
                clipped_v = det.y1 <= 8.0 or det.y2 >= float(intrinsics.height - 8)
                clipped_h = det.x1 <= 8.0 or det.x2 >= float(intrinsics.width - 8)
                if not clipped_v and det.height > 40.0 and intrinsics.fy > 1e-6:
                    obs_h = float(np.clip(depth_val * det.height / intrinsics.fy, 0.70, 2.20))
                    if self._calibrated_height_m is None:
                        self._calibrated_height_m = obs_h
                    else:
                        self._calibrated_height_m = 0.85 * self._calibrated_height_m + 0.15 * obs_h
                if not clipped_h and det.width > 20.0 and intrinsics.fx > 1e-6:
                    obs_w = float(np.clip(depth_val * det.width / intrinsics.fx, 0.25, 0.90))
                    if self._calibrated_width_m is None:
                        self._calibrated_width_m = obs_w
                    else:
                        self._calibrated_width_m = 0.85 * self._calibrated_width_m + 0.15 * obs_w
        else:
            raw_dist = self._measure_monocular(det, intrinsics, use_calibrated=True)
            if raw_dist is not None:
                source = DistanceSource.MONO

        if raw_dist is not None:
            if self._filtered_distance_m is None:
                self._filtered_distance_m = raw_dist
            else:
                a = self.distance_ema_alpha
                self._filtered_distance_m = (1.0 - a) * self._filtered_distance_m + a * raw_dist

        if self._filtered_bearing_rad is None:
            self._filtered_bearing_rad = raw_bearing
        else:
            b = self.bearing_ema_alpha
            self._filtered_bearing_rad = (1.0 - b) * self._filtered_bearing_rad + b * raw_bearing

        return DistanceEstimate(
            distance_m=self._filtered_distance_m,
            raw_distance_m=raw_dist,
            bearing_rad=self._filtered_bearing_rad,
            source=source,
            depth_valid_ratio=valid_ratio,
            obstacle_too_close=obstacle_close,
            obstacle_distance_m=obstacle_dist,
        )
