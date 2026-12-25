"""Web follow mode with two fixed appearance references and conservative association."""
import base64
import math

import cv2
import numpy as np

from person_follower.appearance import compare_appearance, extract_appearance
from person_follower.tracker import PersonLockTracker, box_iou
from person_follower.types import AppearanceFeature, DistanceSource, FollowerState, TrackUpdate


def clothing_feature(image, det):
    """Soften HSV bin boundaries so exposure and grey fabric cause fewer dropouts."""
    feature = extract_appearance(image, det)
    if feature is None:
        return None

    def smooth(hs, value):
        bins = hs.reshape(16, 8)
        # Hue wraps around red and becomes noisy on nearly neutral fabric.
        color = .6 * bins + .2 * (np.roll(bins, 1, 0) + np.roll(bins, -1, 0))
        color[:, 0] = color[:, 0].mean()
        color = cv2.GaussianBlur(color, (3, 1), .65, borderType=cv2.BORDER_REPLICATE)
        brightness = cv2.GaussianBlur(value.reshape(1, 8), (3, 1), .65,
                                      borderType=cv2.BORDER_REPLICATE)
        return color.ravel(), brightness.ravel()

    upper = smooth(feature.upper_hs, feature.upper_v)
    lower = smooth(feature.lower_hs, feature.lower_v) if feature.lower_hs is not None else (None, None)
    return AppearanceFeature(*upper, *lower)


class PhotoTracker(PersonLockTracker):
    def __init__(self, original, estimator):
        super().__init__(estimator, original.lock_min_distance_m, original.lock_max_distance_m,
                         math.degrees(original.lock_max_bearing_rad), original.lock_confirm_frames)
        self.clear_photos()

    def clear_photos(self):
        self.references = {}
        self.pending = None
        self.receipt = None
        self.following = False
        self.last_depth = None
        self.candidate_depth = None
        self.request_relock()

    def request_photo(self, request, side):
        if self.following or side not in ('front', 'back'):
            return
        if side == 'back' and 'front' not in self.references:
            return
        if self.receipt and self.receipt[0] == request:
            return
        self.pending = (request, side)

    def _capture(self, image, depth, detections, intr):
        if len(detections) != 1:
            return '', '请单独站在画面中央，确保只有一个人体框'
        det = detections[0]
        est = self._estimator.measure_candidate(det, depth, intr)
        if abs(est.bearing_rad) > self.lock_max_bearing_rad or det.height < intr.height * .30:
            return '', '请靠近一些并站到画面中央'
        if est.distance_m is None or not self.lock_min_distance_m <= est.distance_m <= self.lock_max_distance_m:
            return '', '请站在车前约 1.5 至 2 米处'
        feature = clothing_feature(image, det)
        if feature is None:
            return '', '请让上半身清晰入镜后重拍'
        crop = image[max(0, int(det.y1)):int(det.y2), max(0, int(det.x1)):int(det.x2)]
        thumb = cv2.resize(crop, (max(1, round(144 * det.width / det.height)), 144),
                           interpolation=cv2.INTER_AREA)
        ok, data = cv2.imencode('.jpg', thumb, [cv2.IMWRITE_JPEG_QUALITY, 78])
        if not ok:
            return '', '图像处理失败，请重拍'
        side = self.pending[1]
        if side == 'front':
            self.references.clear()
        self.references[side] = feature
        return base64.b64encode(data).decode('ascii'), ''

    def _wait(self, reason):
        self._state = FollowerState.REACQUIRE if self._locked_track_id else FollowerState.SEARCHING
        self._candidate_box = self.candidate_depth = None
        self._candidate_hits = 0
        return TrackUpdate(self._state, None, None, self._locked_track_id,
                           self._last_bearing_rad, detail=reason)

    def _match(self, image, depth, detections, intr, now):
        predicted = self._predict_box(now)
        elapsed = now - self._last_seen_time if predicted else 0.
        self.wait_reason = 'no person' if not detections else 'outside lock range'
        candidates = []
        for index, det in enumerate(detections):
            est = self._estimator.measure_candidate(det, depth, intr)
            if est.distance_m is None:
                continue
            if predicted is None and (abs(est.bearing_rad) > self.lock_max_bearing_rad or
                                      not self.lock_min_distance_m <= est.distance_m <= self.lock_max_distance_m):
                continue
            feature = clothing_feature(image, det)
            similarity = max(compare_appearance(ref, feature) for ref in self.references.values())
            single = len(detections) == 1 and det.confidence >= .40
            continuous = predicted is not None and elapsed < .45 and box_iou(predicted, det) >= .40
            centered = abs(est.bearing_rad) <= self.lock_max_bearing_rad
            if similarity < .50:
                self.wait_reason = 'appearance mismatch'
                continue
            # Only compare measured ranges. A box-size estimate is not a depth observation.
            measured = est.distance_m if est.source == DistanceSource.DEPTH else None
            score = similarity
            if predicted and elapsed < 1.5:
                delta = math.hypot(det.cx - predicted.cx, det.cy - predicted.cy)
                scale = max(40., predicted.height)
                if delta > scale * (.45 + elapsed):
                    self.wait_reason = 'position jump'
                    continue
                motion = .5 * box_iou(predicted, det) + .5 * max(0., 1. - delta / scale)
                score += .20 * motion * (1. - elapsed / 1.5)
                if self.last_depth is not None and measured is not None:
                    error = abs(measured - self.last_depth)
                    tolerance = .24 + 1.4 * elapsed
                    if error > tolerance:
                        self.wait_reason = 'depth jump'
                        continue
                    score += .20 * (1. - error / tolerance)
            threshold = .68 if self._state == FollowerState.LOCKED else .76
            if single and continuous and measured is not None and self.last_depth is not None:
                threshold = .54
            elif single and centered:
                threshold = .60 if predicted is None or continuous else .65
            candidates.append((score, index, similarity, measured, est, threshold))
        candidates.sort(key=lambda item: item[0], reverse=True)
        if not candidates:
            return None
        best = candidates[0]
        if best[2] < best[5]:
            self.wait_reason = 'appearance mismatch'
            return None
        if len(candidates) > 1 and best[0] - candidates[1][0] < .15:
            self.wait_reason = 'ambiguous people'
            return None
        if self._has_overlapping_distractor(detections, best[1]):
            self.wait_reason = 'overlapping people'
            return None
        return best[:5]

    def update(self, bgr_image, depth_m, detections, intrinsics, now):
        if not self.enabled:
            return super().update(bgr_image, depth_m, detections, intrinsics, now)
        if not self.following:
            if self.pending:
                thumbnail, error = self._capture(bgr_image, depth_m, detections, intrinsics)
                self.receipt = (*self.pending, thumbnail, error)
                self.pending = None
            return self._wait('preview')

        match = self._match(bgr_image, depth_m, detections, intrinsics, now)
        if match is None:
            return self._wait(self.wait_reason)
        _, index, similarity, measured, est = match
        det = detections[index]
        if self._state != FollowerState.LOCKED:
            same = self._candidate_box is not None and box_iou(self._candidate_box, det) >= .40
            if measured is not None and self.candidate_depth is not None:
                same = same and abs(measured - self.candidate_depth) < .25
            self._candidate_hits = self._candidate_hits + 1 if same else 1
            self._candidate_box, self.candidate_depth = det, measured
            if self._candidate_hits < self.lock_confirm_frames:
                return TrackUpdate(self._state, det, est, self._locked_track_id, est.bearing_rad,
                                   detail='confirming photo match')
            if self._locked_track_id is None:
                self._locked_track_id = self._next_track_id
                self._next_track_id += 1
            self._estimator.reset_target_filter()
        # Keep the two original photos authoritative, including after an occlusion.
        estimate = self._commit_lock_observation(det, None, detections, index, depth_m,
                                                 intrinsics, now, similarity)
        self.last_depth = measured
        return TrackUpdate(self._state, det, estimate, self._locked_track_id,
                           estimate.bearing_rad, detail='photo match %.2f' % similarity)
