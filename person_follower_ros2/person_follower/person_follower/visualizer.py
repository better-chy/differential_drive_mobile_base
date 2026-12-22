"""Debug image overlay renderer for RViz / rqt_image_view verification."""

import math
from typing import List, Optional

import cv2
import numpy as np

from person_follower.types import Detection, FollowerState, TrackUpdate, VelocityCommand


def render_debug_frame(
    bgr_image: np.ndarray,
    detections: List[Detection],
    track: TrackUpdate,
    cmd: VelocityCommand,
    fps: float = 0.0,
) -> np.ndarray:
    """Draw detections, locked target, distance source, and velocity onto a copy of the frame."""
    vis = bgr_image.copy()
    h, w = vis.shape[:2]

    # Optical center guide line.
    cv2.line(vis, (w // 2, 0), (w // 2, h), (90, 90, 90), 1, cv2.LINE_AA)

    for det in detections:
        p1 = (int(round(det.x1)), int(round(det.y1)))
        p2 = (int(round(det.x2)), int(round(det.y2)))
        cv2.rectangle(vis, p1, p2, (180, 180, 180), 1)
        cv2.putText(
            vis,
            'person %.2f' % det.confidence,
            (p1[0], max(16, p1[1] - 4)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (200, 200, 200),
            1,
            cv2.LINE_AA,
        )

    if track.locked_detection is not None:
        det = track.locked_detection
        p1 = (int(round(det.x1)), int(round(det.y1)))
        p2 = (int(round(det.x2)), int(round(det.y2)))
        color = (0, 220, 0) if track.state == FollowerState.LOCKED else (0, 200, 255)
        cv2.rectangle(vis, p1, p2, color, 3)

        # Torso ROI used for depth & appearance.
        tx1 = int(round(det.x1 + 0.25 * det.width))
        tx2 = int(round(det.x1 + 0.75 * det.width))
        ty1 = int(round(det.y1 + 0.20 * det.height))
        ty2 = int(round(det.y1 + 0.60 * det.height))
        cv2.rectangle(vis, (tx1, ty1), (tx2, ty2), (255, 200, 0), 1)

        label = 'LOCK #%s' % (track.locked_track_id if track.locked_track_id is not None else '?')
        if track.locked_distance is not None and track.locked_distance.distance_m is not None:
            est = track.locked_distance
            label += ' %.2fm [%s] %+.1fdeg' % (
                est.distance_m,
                est.source.value.upper(),
                math.degrees(est.bearing_rad),
            )
        cv2.putText(
            vis,
            label,
            (p1[0], max(20, p1[1] - 8)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            color,
            2,
            cv2.LINE_AA,
        )

    # Top HUD bar.
    cv2.rectangle(vis, (0, 0), (w, 56), (25, 25, 25), -1)
    hud1 = 'STATE: %s | v=%+.2f m/s  w=%+.2f rad/s | %.1f FPS' % (
        track.state.value,
        cmd.linear_x,
        cmd.angular_z,
        fps,
    )
    hud2 = '%s | %s' % (track.detail, cmd.reason)
    cv2.putText(vis, hud1, (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.putText(vis, hud2, (10, 44), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (180, 230, 255), 1, cv2.LINE_AA)

    if track.locked_distance is not None and track.locked_distance.obstacle_too_close:
        cv2.putText(
            vis,
            'OBSTACLE STOP!',
            (max(10, w // 2 - 110), h - 20),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (0, 0, 255),
            2,
            cv2.LINE_AA,
        )

    return vis
