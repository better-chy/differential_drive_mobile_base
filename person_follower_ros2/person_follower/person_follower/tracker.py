"""Person target lock-on tracker with motion prediction and HSV re-identification."""

import math
from typing import List, Optional, Tuple

import numpy as np

from person_follower.appearance import blend_appearance, compare_appearance, extract_appearance
from person_follower.distance_estimator import DistanceEstimator, compute_bearing_rad
from person_follower.types import (
    AppearanceFeature,
    CameraIntrinsics,
    Detection,
    DistanceEstimate,
    FollowerState,
    TrackUpdate,
)


def box_iou(a: Detection, b: Detection) -> float:
    xx1 = max(a.x1, b.x1)
    yy1 = max(a.y1, b.y1)
    xx2 = min(a.x2, b.x2)
    yy2 = min(a.y2, b.y2)
    inter = max(0.0, xx2 - xx1) * max(0.0, yy2 - yy1)
    if inter <= 0.0:
        return 0.0
    union = a.area + b.area - inter
    return float(inter / union) if union > 1e-6 else 0.0


class PersonLockTracker:
    """Locks onto the closest person in front and resists passerby distractors."""

    def __init__(
        self,
        distance_estimator: DistanceEstimator,
        lock_min_distance_m: float = 0.65,
        lock_max_distance_m: float = 2.80,
        lock_max_bearing_deg: float = 22.0,
        lock_confirm_frames: int = 5,
        lost_coast_timeout_s: float = 0.90,
        reacquire_timeout_s: float = 15.0,
        appearance_weight: float = 0.45,
        reacquire_appearance_threshold: float = 0.58,
    ) -> None:
        self._estimator = distance_estimator
        self.lock_min_distance_m = float(lock_min_distance_m)
        self.lock_max_distance_m = float(lock_max_distance_m)
        self.lock_max_bearing_rad = math.radians(float(lock_max_bearing_deg))
        self.lock_confirm_frames = max(1, int(lock_confirm_frames))
        self.lost_coast_timeout_s = float(lost_coast_timeout_s)
        self.reacquire_timeout_s = float(reacquire_timeout_s)
        self.appearance_weight = float(np.clip(appearance_weight, 0.0, 0.9))
        self.reacquire_appearance_threshold = float(reacquire_appearance_threshold)

        self._enabled = False
        self._state = FollowerState.IDLE
        self._next_track_id = 1
        self._locked_track_id: Optional[int] = None
        self._locked_box: Optional[Detection] = None
        self._locked_vel: Tuple[float, float] = (0.0, 0.0)
        self._locked_appearance: Optional[AppearanceFeature] = None
        self._last_seen_time: Optional[float] = None
        self._lost_since: Optional[float] = None
        self._last_bearing_rad: float = 0.0

        # Candidate confirmation buffer during SEARCHING / REACQUIRE.
        self._candidate_box: Optional[Detection] = None
        self._candidate_hits: int = 0
        self._reacquire_hits: int = 0

    @property
    def state(self) -> FollowerState:
        return self._state

    @property
    def enabled(self) -> bool:
        return self._enabled

    def set_enabled(self, enabled: bool) -> None:
        enabled = bool(enabled)
        if enabled == self._enabled:
            return
        self._enabled = enabled
        if not enabled:
            self._state = FollowerState.IDLE
            self._candidate_box = None
            self._candidate_hits = 0
            self._reacquire_hits = 0
        else:
            self.request_relock()

    def request_relock(self) -> None:
        """Clear locked target and start searching for a person in front."""
        self._locked_track_id = None
        self._locked_box = None
        self._locked_vel = (0.0, 0.0)
        self._locked_appearance = None
        self._last_seen_time = None
        self._lost_since = None
        self._last_bearing_rad = 0.0
        self._candidate_box = None
        self._candidate_hits = 0
        self._reacquire_hits = 0
        self._estimator.reset_target_filter()
        self._state = FollowerState.SEARCHING if self._enabled else FollowerState.IDLE

    def _predict_box(self, now: float) -> Optional[Detection]:
        if self._locked_box is None:
            return None
        if self._last_seen_time is None:
            return self._locked_box
        dt = max(0.0, min(0.35, now - self._last_seen_time))
        dx = self._locked_vel[0] * dt
        dy = self._locked_vel[1] * dt
        b = self._locked_box
        return Detection(
            x1=b.x1 + dx,
            y1=b.y1 + dy,
            x2=b.x2 + dx,
            y2=b.y2 + dy,
            confidence=b.confidence,
            class_id=b.class_id,
        )

    def _select_initial_candidate(
        self,
        detections: List[Detection],
        depth_m: Optional[np.ndarray],
        intrinsics: CameraIntrinsics,
    ) -> Optional[Tuple[Detection, DistanceEstimate]]:
        best: Optional[Tuple[float, Detection, DistanceEstimate]] = None
        for det in detections:
            est = self._estimator.measure_candidate(det, depth_m, intrinsics)
            if est.distance_m is None:
                continue
            if not (self.lock_min_distance_m <= est.distance_m <= self.lock_max_distance_m):
                continue
            if abs(est.bearing_rad) > self.lock_max_bearing_rad:
                continue
            # Prefer closest person near optical center.
            cost = est.distance_m + 0.8 * abs(est.bearing_rad)
            if best is None or cost < best[0]:
                best = (cost, det, est)
        if best is None:
            return None
        return best[1], best[2]

    def _match_locked(
        self,
        detections: List[Detection],
        appearances: List[Optional[AppearanceFeature]],
        now: float,
    ) -> Tuple[Optional[int], float, float]:
        """Return (best_index, combined_score, appearance_sim) for locked target."""
        pred = self._predict_box(now)
        if pred is None or not detections:
            return None, 0.0, 0.0

        ref_scale = max(pred.width, pred.height, 40.0)
        best_idx: Optional[int] = None
        best_score = 0.0
        best_app_sim = 0.0

        for idx, det in enumerate(detections):
            dist_px = math.hypot(det.cx - pred.cx, det.cy - pred.cy)
            if dist_px > 1.85 * ref_scale:
                continue

            iou = box_iou(pred, det)
            center_sim = max(0.0, 1.0 - dist_px / (1.85 * ref_scale))
            size_ratio = min(det.height, pred.height) / max(det.height, pred.height, 1.0)
            motion_score = 0.45 * iou + 0.35 * center_sim + 0.20 * size_ratio

            app_sim = compare_appearance(self._locked_appearance, appearances[idx])
            if self._locked_appearance is not None and appearances[idx] is not None:
                w_app = self.appearance_weight
                score = (1.0 - w_app) * motion_score + w_app * app_sim
                # Reject obvious distractor swap if appearance diverges strongly and IoU is low.
                if app_sim < 0.32 and iou < 0.25:
                    continue
            else:
                score = motion_score

            if score > best_score:
                best_score = score
                best_idx = idx
                best_app_sim = app_sim

        if best_idx is not None and best_score >= 0.34:
            return best_idx, best_score, best_app_sim
        return None, 0.0, 0.0

    def _match_reacquire(
        self,
        detections: List[Detection],
        appearances: List[Optional[AppearanceFeature]],
    ) -> Tuple[Optional[int], float]:
        if self._locked_appearance is None or not detections:
            return None, 0.0
        best_idx: Optional[int] = None
        best_sim = 0.0
        for idx, feat in enumerate(appearances):
            sim = compare_appearance(self._locked_appearance, feat)
            if sim > best_sim:
                best_sim = sim
                best_idx = idx
        if best_idx is not None and best_sim >= self.reacquire_appearance_threshold:
            return best_idx, best_sim
        return None, 0.0

    def _has_overlapping_distractor(self, detections: List[Detection], target_idx: int) -> bool:
        target = detections[target_idx]
        for idx, det in enumerate(detections):
            if idx == target_idx:
                continue
            if box_iou(target, det) >= 0.15:
                return True
        return False

    def _commit_lock_observation(
        self,
        det: Detection,
        feat: Optional[AppearanceFeature],
        detections: List[Detection],
        det_idx: int,
        depth_m: Optional[np.ndarray],
        intrinsics: CameraIntrinsics,
        now: float,
        app_sim: float,
    ) -> DistanceEstimate:
        if self._locked_box is not None and self._last_seen_time is not None:
            dt = now - self._last_seen_time
            if 0.005 <= dt <= 0.5:
                vx = (det.cx - self._locked_box.cx) / dt
                vy = (det.cy - self._locked_box.cy) / dt
                self._locked_vel = (
                    0.6 * self._locked_vel[0] + 0.4 * vx,
                    0.6 * self._locked_vel[1] + 0.4 * vy,
                )
            else:
                self._locked_vel = (0.0, 0.0)
        else:
            self._locked_vel = (0.0, 0.0)

        self._locked_box = det
        self._last_seen_time = now
        self._lost_since = None
        self._state = FollowerState.LOCKED

        if feat is not None:
            if self._locked_appearance is None:
                self._locked_appearance = feat
            elif not self._has_overlapping_distractor(detections, det_idx) and app_sim >= 0.45:
                self._locked_appearance = blend_appearance(self._locked_appearance, feat, alpha=0.05)

        est = self._estimator.update_locked_target(det, depth_m, intrinsics)
        self._last_bearing_rad = est.bearing_rad
        return est

    def update(
        self,
        bgr_image: np.ndarray,
        depth_m: Optional[np.ndarray],
        detections: List[Detection],
        intrinsics: CameraIntrinsics,
        now: float,
    ) -> TrackUpdate:
        """Advance lock-on state machine by one camera frame."""
        if not self._enabled or self._state == FollowerState.IDLE:
            return TrackUpdate(
                state=FollowerState.IDLE,
                locked_detection=None,
                locked_distance=None,
                locked_track_id=None,
                last_bearing_rad=0.0,
                detail='follower idle',
            )

        appearances = [extract_appearance(bgr_image, det) for det in detections]

        if self._state == FollowerState.SEARCHING:
            cand = self._select_initial_candidate(detections, depth_m, intrinsics)
            if cand is None:
                self._candidate_box = None
                self._candidate_hits = 0
                return TrackUpdate(
                    state=FollowerState.SEARCHING,
                    locked_detection=None,
                    locked_distance=None,
                    locked_track_id=None,
                    last_bearing_rad=0.0,
                    candidate_progress=0.0,
                    detail='searching for person in front',
                )

            det, est = cand
            if self._candidate_box is not None and box_iou(self._candidate_box, det) >= 0.25:
                self._candidate_hits += 1
            else:
                self._candidate_hits = 1
            self._candidate_box = det

            progress = min(1.0, float(self._candidate_hits) / float(self.lock_confirm_frames))
            if self._candidate_hits >= self.lock_confirm_frames:
                self._locked_track_id = self._next_track_id
                self._next_track_id += 1
                det_idx = detections.index(det)
                self._estimator.reset_target_filter()
                locked_est = self._commit_lock_observation(
                    det=det,
                    feat=appearances[det_idx],
                    detections=detections,
                    det_idx=det_idx,
                    depth_m=depth_m,
                    intrinsics=intrinsics,
                    now=now,
                    app_sim=1.0,
                )
                return TrackUpdate(
                    state=FollowerState.LOCKED,
                    locked_detection=det,
                    locked_distance=locked_est,
                    locked_track_id=self._locked_track_id,
                    last_bearing_rad=self._last_bearing_rad,
                    candidate_progress=1.0,
                    detail='locked target #%d' % self._locked_track_id,
                )

            return TrackUpdate(
                state=FollowerState.SEARCHING,
                locked_detection=det,
                locked_distance=est,
                locked_track_id=None,
                last_bearing_rad=compute_bearing_rad(det, intrinsics),
                candidate_progress=progress,
                detail='confirming target (%d/%d)' % (self._candidate_hits, self.lock_confirm_frames),
            )

        if self._state in (FollowerState.LOCKED, FollowerState.LOST_COASTING):
            match_idx, score, app_sim = self._match_locked(detections, appearances, now)
            if match_idx is None and self._state == FollowerState.LOST_COASTING:
                # While briefly lost, also allow appearance-based re-lock if person shifted further.
                re_idx, re_sim = self._match_reacquire(detections, appearances)
                if re_idx is not None:
                    match_idx = re_idx
                    score = re_sim
                    app_sim = re_sim

            if match_idx is not None:
                det = detections[match_idx]
                locked_est = self._commit_lock_observation(
                    det=det,
                    feat=appearances[match_idx],
                    detections=detections,
                    det_idx=match_idx,
                    depth_m=depth_m,
                    intrinsics=intrinsics,
                    now=now,
                    app_sim=app_sim,
                )
                return TrackUpdate(
                    state=FollowerState.LOCKED,
                    locked_detection=det,
                    locked_distance=locked_est,
                    locked_track_id=self._locked_track_id,
                    last_bearing_rad=self._last_bearing_rad,
                    candidate_progress=1.0,
                    detail='tracking #%d (score=%.2f app=%.2f)' % (self._locked_track_id or 0, score, app_sim),
                )

            # Target not seen in this frame.
            if self._lost_since is None:
                self._lost_since = now
            lost_dt = now - self._lost_since
            if lost_dt <= self.lost_coast_timeout_s:
                self._state = FollowerState.LOST_COASTING
                return TrackUpdate(
                    state=FollowerState.LOST_COASTING,
                    locked_detection=None,
                    locked_distance=None,
                    locked_track_id=self._locked_track_id,
                    last_bearing_rad=self._last_bearing_rad,
                    detail='target lost %.2fs (coasting)' % lost_dt,
                )

            self._state = FollowerState.REACQUIRE
            self._reacquire_hits = 0
            return TrackUpdate(
                state=FollowerState.REACQUIRE,
                locked_detection=None,
                locked_distance=None,
                locked_track_id=self._locked_track_id,
                last_bearing_rad=self._last_bearing_rad,
                detail='stopped; waiting to reacquire locked person',
            )

        # FollowerState.REACQUIRE
        lost_dt = (now - self._lost_since) if self._lost_since is not None else 0.0
        re_idx, re_sim = self._match_reacquire(detections, appearances)
        if re_idx is not None:
            self._reacquire_hits += 1
            if self._reacquire_hits >= 2:
                det = detections[re_idx]
                locked_est = self._commit_lock_observation(
                    det=det,
                    feat=appearances[re_idx],
                    detections=detections,
                    det_idx=re_idx,
                    depth_m=depth_m,
                    intrinsics=intrinsics,
                    now=now,
                    app_sim=re_sim,
                )
                self._reacquire_hits = 0
                return TrackUpdate(
                    state=FollowerState.LOCKED,
                    locked_detection=det,
                    locked_distance=locked_est,
                    locked_track_id=self._locked_track_id,
                    last_bearing_rad=self._last_bearing_rad,
                    candidate_progress=1.0,
                    detail='reacquired #%d (app=%.2f)' % (self._locked_track_id or 0, re_sim),
                )
        else:
            self._reacquire_hits = 0

        if lost_dt > self.reacquire_timeout_s:
            detail = 'reacquire timed out (%.0fs); call /person_follower/relock or return in view' % lost_dt
        else:
            detail = 'waiting for locked person (%.1f/%.0fs)' % (lost_dt, self.reacquire_timeout_s)

        return TrackUpdate(
            state=FollowerState.REACQUIRE,
            locked_detection=None,
            locked_distance=None,
            locked_track_id=self._locked_track_id,
            last_bearing_rad=self._last_bearing_rad,
            detail=detail,
        )
