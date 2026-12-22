"""Unit tests for target lock-on, passerby rejection, and re-acquisition."""

import numpy as np

from person_follower.distance_estimator import DistanceEstimator
from person_follower.tracker import PersonLockTracker
from person_follower.types import CameraIntrinsics, Detection, FollowerState


def _paint_person(img: np.ndarray, det: Detection, upper_bgr, lower_bgr) -> None:
    x1, y1, x2, y2 = int(det.x1), int(det.y1), int(det.x2), int(det.y2)
    mid_y = int(y1 + 0.52 * (y2 - y1))
    img[y1:mid_y, x1:x2] = upper_bgr
    img[mid_y:y2, x1:x2] = lower_bgr


def test_lock_selects_closest_frontal_person_and_ignores_side_passerby():
    intr = CameraIntrinsics.from_fov(848, 480, 94.0, 68.0)
    est = DistanceEstimator()
    tracker = PersonLockTracker(est, lock_confirm_frames=3, lock_max_bearing_deg=20.0)
    tracker.set_enabled(True)

    owner = Detection(360, 70, 488, 430, 0.95)
    side_stranger = Detection(40, 80, 170, 430, 0.95)  # far left > 20 deg

    img = np.full((480, 848, 3), 120, dtype=np.uint8)
    _paint_person(img, owner, (20, 30, 220), (30, 30, 40))  # red jacket, dark pants
    _paint_person(img, side_stranger, (220, 180, 20), (180, 180, 180))  # cyan shirt

    depth = np.full((480, 848), 1.30, dtype=np.float32)

    t = 10.0
    for i in range(3):
        upd = tracker.update(img, depth, [side_stranger, owner], intr, now=t + i * 0.05)

    assert upd.state == FollowerState.LOCKED
    assert upd.locked_detection is not None
    assert abs(upd.locked_detection.cx - owner.cx) < 1.0


def test_resists_passerby_crossing_and_reacquires_owner():
    intr = CameraIntrinsics.from_fov(848, 480, 94.0, 68.0)
    est = DistanceEstimator()
    tracker = PersonLockTracker(
        est,
        lock_confirm_frames=2,
        lost_coast_timeout_s=0.5,
        reacquire_timeout_s=10.0,
        reacquire_appearance_threshold=0.55,
    )
    tracker.set_enabled(True)

    owner = Detection(360, 70, 488, 430, 0.95)
    depth = np.full((480, 848), 1.20, dtype=np.float32)

    img = np.full((480, 848, 3), 120, dtype=np.uint8)
    _paint_person(img, owner, (20, 30, 220), (40, 40, 50))  # distinctive red top

    t = 1.0
    for _ in range(3):
        upd = tracker.update(img, depth, [owner], intr, now=t)
        t += 0.05
    assert upd.state == FollowerState.LOCKED
    locked_id = upd.locked_track_id

    # Owner disappears; only a totally different stranger (bright green top) enters nearby
    stranger = Detection(370, 75, 495, 425, 0.92)
    img_stranger = np.full((480, 848, 3), 120, dtype=np.uint8)
    _paint_person(img_stranger, stranger, (30, 230, 30), (220, 220, 40))

    # Advance past lost_coast_timeout_s with only stranger in view -> should NOT lock stranger!
    # Put stranger shifted slightly so IoU is low while appearance diverges completely
    stranger_shifted = Detection(520, 75, 645, 425, 0.92)
    img_stranger2 = np.full((480, 848, 3), 120, dtype=np.uint8)
    _paint_person(img_stranger2, stranger_shifted, (30, 230, 30), (220, 220, 40))

    for _ in range(15):
        upd = tracker.update(img_stranger2, depth, [stranger_shifted], intr, now=t)
        t += 0.05
    assert upd.state == FollowerState.REACQUIRE

    # Owner steps back into frame on the left side -> reacquired in 2 frames!
    owner_returned = Detection(180, 70, 308, 430, 0.94)
    img_return = np.full((480, 848, 3), 120, dtype=np.uint8)
    _paint_person(img_return, owner_returned, (20, 30, 220), (40, 40, 50))
    _paint_person(img_return, stranger_shifted, (30, 230, 30), (220, 220, 40))

    for _ in range(3):
        upd = tracker.update(img_return, depth, [stranger_shifted, owner_returned], intr, now=t)
        t += 0.05

    assert upd.state == FollowerState.LOCKED
    assert upd.locked_track_id == locked_id
    assert upd.locked_detection is not None
    assert abs(upd.locked_detection.cx - owner_returned.cx) < 1.0


def test_relock_resets_state_to_searching():
    intr = CameraIntrinsics.from_fov(848, 480, 94.0, 68.0)
    est = DistanceEstimator()
    tracker = PersonLockTracker(est, lock_confirm_frames=1)
    tracker.set_enabled(True)

    owner = Detection(360, 70, 488, 430, 0.95)
    img = np.full((480, 848, 3), 120, dtype=np.uint8)
    _paint_person(img, owner, (20, 30, 220), (40, 40, 50))
    depth = np.full((480, 848), 1.20, dtype=np.float32)

    upd = tracker.update(img, depth, [owner], intr, now=1.0)
    assert upd.state == FollowerState.LOCKED

    tracker.request_relock()
    assert tracker.state == FollowerState.SEARCHING
