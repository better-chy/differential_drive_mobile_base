"""Smooth differential-drive person-following controller with safety clamping."""

import math
from typing import Optional

from person_follower.types import FollowerState, TrackUpdate, VelocityCommand


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def _slew_rate(current: float, target: float, max_accel: float, max_decel: float, dt: float) -> float:
    """Rate-limit velocity change with faster deceleration than acceleration."""
    if dt <= 0.0:
        return current
    delta = target - current
    if abs(target) < abs(current) or (target * current < 0.0):
        step = max_decel * dt
    else:
        step = max_accel * dt
    if abs(delta) <= step:
        return target
    return current + math.copysign(step, delta)


class FollowController:
    """Computes smooth (linear.x, angular.z) from TrackUpdate at fixed control rate."""

    def __init__(
        self,
        target_distance_m: float = 1.25,
        distance_deadband_m: float = 0.15,
        stop_distance_m: float = 0.70,
        bearing_deadband_deg: float = 4.0,
        allow_reverse: bool = False,
        reverse_trigger_distance_m: float = 0.50,
        kp_linear: float = 0.65,
        kd_linear: float = 0.08,
        kp_angular: float = 1.35,
        kd_angular: float = 0.12,
        max_linear_speed: float = 0.60,
        max_reverse_speed: float = 0.15,
        max_angular_speed: float = 0.80,
        max_linear_accel: float = 0.45,
        max_linear_decel: float = 1.00,
        max_angular_accel: float = 1.50,
        turn_slowdown_angle_deg: float = 35.0,
        search_turn_on_loss: bool = True,
        search_turn_speed_rad_s: float = 0.25,
    ) -> None:
        self.target_distance_m = float(target_distance_m)
        self.distance_deadband_m = float(distance_deadband_m)
        self.stop_distance_m = float(stop_distance_m)
        self.bearing_deadband_rad = math.radians(float(bearing_deadband_deg))
        self.allow_reverse = bool(allow_reverse)
        self.reverse_trigger_distance_m = float(reverse_trigger_distance_m)

        self.kp_linear = float(kp_linear)
        self.kd_linear = float(kd_linear)
        self.kp_angular = float(kp_angular)
        self.kd_angular = float(kd_angular)

        self.max_linear_speed = float(max_linear_speed)
        self.max_reverse_speed = float(max_reverse_speed)
        self.max_angular_speed = float(max_angular_speed)
        self.max_linear_accel = float(max_linear_accel)
        self.max_linear_decel = float(max_linear_decel)
        self.max_angular_accel = float(max_angular_accel)
        self.turn_slowdown_angle_rad = max(0.15, math.radians(float(turn_slowdown_angle_deg)))
        self.search_turn_on_loss = bool(search_turn_on_loss)
        self.search_turn_speed_rad_s = float(search_turn_speed_rad_s)

        self._cur_linear = 0.0
        self._cur_angular = 0.0
        self._prev_dist_err: Optional[float] = None
        self._prev_bearing: Optional[float] = None

    def reset(self) -> None:
        self._cur_linear = 0.0
        self._cur_angular = 0.0
        self._prev_dist_err = None
        self._prev_bearing = None

    def compute(
        self,
        track: Optional[TrackUpdate],
        dt: float,
        image_fresh: bool = True,
    ) -> VelocityCommand:
        """Compute rate-limited Twist command for the current control tick."""
        dt = _clamp(float(dt), 0.001, 0.25)

        if not image_fresh or track is None or track.state in (
            FollowerState.IDLE,
            FollowerState.SEARCHING,
            FollowerState.REACQUIRE,
        ):
            self._prev_dist_err = None
            self._prev_bearing = None
            reason = 'image stale' if not image_fresh else (track.state.value if track else 'no track')
            return self._apply_ramp(0.0, 0.0, dt, reason=reason, immediate_stop=False)

        if track.state == FollowerState.LOST_COASTING:
            self._prev_dist_err = None
            self._prev_bearing = None
            desired_w = 0.0
            if self.search_turn_on_loss and abs(track.last_bearing_rad) > self.bearing_deadband_rad:
                desired_w = math.copysign(
                    min(self.search_turn_speed_rad_s, self.max_angular_speed),
                    track.last_bearing_rad,
                )
            return self._apply_ramp(0.0, desired_w, dt, reason='lost coasting', immediate_stop=False)

        # FollowerState.LOCKED
        est = track.locked_distance
        if est is None or est.distance_m is None:
            return self._apply_ramp(0.0, 0.0, dt, reason='no distance estimate', immediate_stop=False)

        dist = float(est.distance_m)
        bearing = float(est.bearing_rad)

        # 1. Angular PD control (+left, -right)
        if abs(bearing) <= self.bearing_deadband_rad:
            bearing_err = 0.0
        else:
            bearing_err = bearing - math.copysign(self.bearing_deadband_rad, bearing)

        d_bearing = 0.0
        if self._prev_bearing is not None:
            d_bearing = (bearing - self._prev_bearing) / dt
        self._prev_bearing = bearing

        desired_w = _clamp(
            self.kp_angular * bearing_err + self.kd_angular * d_bearing,
            -self.max_angular_speed,
            self.max_angular_speed,
        )

        # 2. Linear PD control with safety stops
        if est.obstacle_too_close:
            self._prev_dist_err = None
            # Forbid forward motion immediately; allow gentle in-place turn only if needed.
            self._cur_linear = min(0.0, self._cur_linear)
            return self._apply_ramp(
                0.0,
                _clamp(desired_w, -0.4 * self.max_angular_speed, 0.4 * self.max_angular_speed),
                dt,
                reason='front obstacle stop',
                immediate_stop=True,
            )

        dist_err = dist - self.target_distance_m
        d_dist = 0.0
        if self._prev_dist_err is not None:
            d_dist = (dist_err - self._prev_dist_err) / dt
        self._prev_dist_err = dist_err

        desired_v = 0.0
        reason = 'following'
        immediate_stop = False

        if dist <= self.stop_distance_m:
            if self.allow_reverse and dist < self.reverse_trigger_distance_m:
                rev_err = self.reverse_trigger_distance_m - dist
                desired_v = -_clamp(self.kp_linear * rev_err, 0.0, self.max_reverse_speed)
                reason = 'too close (reversing)'
            else:
                desired_v = 0.0
                reason = 'within stop distance'
                immediate_stop = True
        elif dist_err > self.distance_deadband_m:
            eff_err = dist_err - self.distance_deadband_m
            raw_v = self.kp_linear * eff_err + self.kd_linear * d_dist
            # Reduce forward speed smoothly when turning sharply toward the target.
            angle_ratio = min(1.0, abs(bearing) / self.turn_slowdown_angle_rad)
            turn_scale = max(0.15, math.cos(angle_ratio * math.pi * 0.5))
            desired_v = _clamp(raw_v * turn_scale, 0.0, self.max_linear_speed)
        else:
            desired_v = 0.0
            reason = 'holding target distance'

        return self._apply_ramp(desired_v, desired_w, dt, reason=reason, immediate_stop=immediate_stop)

    def _apply_ramp(
        self,
        desired_v: float,
        desired_w: float,
        dt: float,
        reason: str,
        immediate_stop: bool,
    ) -> VelocityCommand:
        if immediate_stop and desired_v == 0.0 and self._cur_linear > 0.0:
            # Fast safety brake when person or obstacle is within stop distance.
            self._cur_linear = _slew_rate(
                self._cur_linear, 0.0, self.max_linear_accel, self.max_linear_decel * 2.5, dt
            )
        else:
            self._cur_linear = _slew_rate(
                self._cur_linear, desired_v, self.max_linear_accel, self.max_linear_decel, dt
            )

        self._cur_angular = _slew_rate(
            self._cur_angular, desired_w, self.max_angular_accel, self.max_angular_accel * 1.5, dt
        )

        # Snap tiny residuals to exact zero.
        if abs(self._cur_linear) < 1e-3 and desired_v == 0.0:
            self._cur_linear = 0.0
        if abs(self._cur_angular) < 1e-3 and desired_w == 0.0:
            self._cur_angular = 0.0

        return VelocityCommand(
            linear_x=float(self._cur_linear),
            angular_z=float(self._cur_angular),
            reason=reason,
        )
