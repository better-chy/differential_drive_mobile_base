"""Unit tests for differential-drive FollowController safety and smoothing."""

import math

from person_follower.controller import FollowController
from person_follower.types import (
    Detection,
    DistanceEstimate,
    DistanceSource,
    FollowerState,
    TrackUpdate,
)


def _locked_track(dist_m: float, bearing_deg: float, obstacle: bool = False) -> TrackUpdate:
    return TrackUpdate(
        state=FollowerState.LOCKED,
        locked_detection=Detection(360, 80, 480, 420, 0.9),
        locked_distance=DistanceEstimate(
            distance_m=dist_m,
            raw_distance_m=dist_m,
            bearing_rad=math.radians(bearing_deg),
            source=DistanceSource.DEPTH,
            depth_valid_ratio=0.8,
            obstacle_too_close=obstacle,
            obstacle_distance_m=0.35 if obstacle else None,
        ),
        locked_track_id=1,
        last_bearing_rad=math.radians(bearing_deg),
        detail='locked',
    )


def test_deadband_holds_zero_velocity():
    ctrl = FollowController(target_distance_m=1.25, distance_deadband_m=0.15, bearing_deadband_deg=4.0)
    cmd = ctrl.compute(_locked_track(dist_m=1.30, bearing_deg=2.0), dt=0.05)
    assert cmd.linear_x == 0.0
    assert cmd.angular_z == 0.0


def test_forward_and_left_turn_signs():
    ctrl = FollowController(
        target_distance_m=1.20,
        distance_deadband_m=0.10,
        max_linear_speed=0.60,
        max_angular_speed=0.80,
    )
    # Run several ticks so slew-rate ramp builds up speed
    cmd = None
    for _ in range(20):
        cmd = ctrl.compute(_locked_track(dist_m=2.20, bearing_deg=18.0), dt=0.05)
    assert cmd is not None
    assert cmd.linear_x > 0.20
    assert cmd.angular_z > 0.15  # target on left -> +Z turn left


def test_no_blind_reverse_when_too_close_by_default():
    ctrl = FollowController(stop_distance_m=0.70, allow_reverse=False)
    for _ in range(10):
        ctrl.compute(_locked_track(dist_m=2.0, bearing_deg=0.0), dt=0.05)
    # Person steps close -> must decelerate cleanly to 0 and never go negative
    for _ in range(15):
        cmd = ctrl.compute(_locked_track(dist_m=0.45, bearing_deg=0.0), dt=0.05)
    assert cmd.linear_x == 0.0


def test_obstacle_stop_blocks_forward_immediately():
    ctrl = FollowController(max_linear_decel=1.0)
    for _ in range(20):
        ctrl.compute(_locked_track(dist_m=2.2, bearing_deg=0.0), dt=0.05)
    cmd = ctrl.compute(_locked_track(dist_m=1.8, bearing_deg=0.0, obstacle=True), dt=0.05)
    assert cmd.linear_x == 0.0
    assert 'obstacle' in cmd.reason


def test_lost_coasting_stops_forward_and_turns_gently_toward_last_bearing():
    ctrl = FollowController(search_turn_on_loss=True, search_turn_speed_rad_s=0.25)
    # Build forward speed first
    for _ in range(15):
        ctrl.compute(_locked_track(dist_m=2.0, bearing_deg=-20.0), dt=0.05)

    lost = TrackUpdate(
        state=FollowerState.LOST_COASTING,
        locked_detection=None,
        locked_distance=None,
        locked_track_id=1,
        last_bearing_rad=math.radians(-20.0),
        detail='coasting',
    )
    for _ in range(20):
        cmd = ctrl.compute(lost, dt=0.05)
    assert cmd.linear_x == 0.0
    assert abs(cmd.angular_z - (-0.25)) < 1e-3


def test_stale_image_ramps_velocity_to_zero():
    ctrl = FollowController()
    for _ in range(20):
        ctrl.compute(_locked_track(dist_m=2.2, bearing_deg=15.0), dt=0.05)
    for _ in range(30):
        cmd = ctrl.compute(_locked_track(dist_m=2.2, bearing_deg=15.0), dt=0.05, image_fresh=False)
    assert cmd.linear_x == 0.0
    assert cmd.angular_z == 0.0
