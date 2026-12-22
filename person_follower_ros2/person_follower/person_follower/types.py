"""Core data types shared across detection, tracking, distance fusion, and control."""

from dataclasses import dataclass
from enum import Enum
from typing import Optional, Tuple

import numpy as np


class FollowerState(str, Enum):
    """High-level state machine for visual person following."""

    IDLE = 'IDLE'
    SEARCHING = 'SEARCHING'
    LOCKED = 'LOCKED'
    LOST_COASTING = 'LOST_COASTING'
    REACQUIRE = 'REACQUIRE'


class DistanceSource(str, Enum):
    """Indicates how target distance was obtained for the current frame."""

    NONE = 'none'
    DEPTH = 'depth'
    MONO = 'mono'


@dataclass
class CameraIntrinsics:
    """Pinhole camera intrinsics for horizontal bearing and monocular fallback."""

    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float

    @classmethod
    def from_fov(cls, width: int, height: int, hfov_deg: float, vfov_deg: float) -> 'CameraIntrinsics':
        import math

        fx = (width * 0.5) / math.tan(math.radians(hfov_deg * 0.5))
        fy = (height * 0.5) / math.tan(math.radians(vfov_deg * 0.5))
        return cls(
            width=int(width),
            height=int(height),
            fx=float(fx),
            fy=float(fy),
            cx=float(width) * 0.5,
            cy=float(height) * 0.5,
        )


@dataclass
class Detection:
    """Single person detection in pixel coordinates of the color image."""

    x1: float
    y1: float
    x2: float
    y2: float
    confidence: float
    class_id: int = 0

    @property
    def width(self) -> float:
        return max(0.0, self.x2 - self.x1)

    @property
    def height(self) -> float:
        return max(0.0, self.y2 - self.y1)

    @property
    def cx(self) -> float:
        return 0.5 * (self.x1 + self.x2)

    @property
    def cy(self) -> float:
        return 0.5 * (self.y1 + self.y2)

    @property
    def area(self) -> float:
        return self.width * self.height

    def as_xyxy(self) -> Tuple[float, float, float, float]:
        return (self.x1, self.y1, self.x2, self.y2)


@dataclass
class AppearanceFeature:
    """Upper/lower torso HSV appearance signature for robust person re-identification."""

    upper_hs: np.ndarray
    upper_v: np.ndarray
    lower_hs: Optional[np.ndarray] = None
    lower_v: Optional[np.ndarray] = None


@dataclass
class DistanceEstimate:
    """Fused target distance and horizontal bearing estimate."""

    distance_m: Optional[float]
    raw_distance_m: Optional[float]
    bearing_rad: float
    source: DistanceSource
    depth_valid_ratio: float = 0.0
    obstacle_too_close: bool = False
    obstacle_distance_m: Optional[float] = None


@dataclass
class TrackUpdate:
    """Result of one tracker update step."""

    state: FollowerState
    locked_detection: Optional[Detection]
    locked_distance: Optional[DistanceEstimate]
    locked_track_id: Optional[int]
    last_bearing_rad: float
    candidate_progress: float = 0.0
    detail: str = ''


@dataclass
class VelocityCommand:
    """Differential-drive velocity command (REP-103: +X forward, +Z turn left)."""

    linear_x: float = 0.0
    angular_z: float = 0.0
    reason: str = ''
