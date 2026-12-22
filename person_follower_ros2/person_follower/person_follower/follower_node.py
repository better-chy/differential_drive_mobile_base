"""ROS 2 Foxy node for visual person following with Orbbec Gemini 305 + chassis_driver."""

import json
import math
import threading
import time
from typing import Optional, Tuple

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from person_follower.controller import FollowController
from person_follower.detector import YoloPersonDetector
from person_follower.distance_estimator import DistanceEstimator
from person_follower.tracker import PersonLockTracker
from person_follower.types import (
    CameraIntrinsics,
    FollowerState,
    TrackUpdate,
    VelocityCommand,
)
from person_follower.visualizer import render_debug_frame

try:
    from chassis_interfaces.msg import ChassisStatus

    _HAS_CHASSIS_INTERFACES = True
except ImportError:
    ChassisStatus = None
    _HAS_CHASSIS_INTERFACES = False


def imgmsg_to_bgr(msg: Image) -> Optional[np.ndarray]:
    """Convert ROS 2 sensor_msgs/Image to OpenCV BGR numpy array without cv_bridge."""
    encoding = msg.encoding.lower()
    h, w = int(msg.height), int(msg.width)
    if h <= 0 or w <= 0:
        return None

    buf = np.frombuffer(msg.data, dtype=np.uint8)
    if encoding in ('bgr8', 'rgb8'):
        channels = 3
    elif encoding in ('bgra8', 'rgba8'):
        channels = 4
    elif encoding == 'mono8':
        channels = 1
    else:
        return None

    row_bytes = int(msg.step)
    if row_bytes < w * channels or buf.size < h * row_bytes:
        return None

    rows = buf[: h * row_bytes].reshape((h, row_bytes))
    if channels == 1:
        gray = rows[:, :w].copy()
        return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

    img = rows[:, : w * channels].reshape((h, w, channels))
    if encoding == 'bgr8':
        return img.copy()
    if encoding == 'rgb8':
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    if encoding == 'bgra8':
        return cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
    if encoding == 'rgba8':
        return cv2.cvtColor(img, cv2.COLOR_RGBA2BGR)
    return None


def imgmsg_to_depth_m(msg: Image) -> Optional[np.ndarray]:
    """Convert ROS 2 depth Image (16UC1 mm or 32FC1 m) to float32 meters."""
    encoding = msg.encoding.lower()
    h, w = int(msg.height), int(msg.width)
    if h <= 0 or w <= 0:
        return None

    buf = np.frombuffer(msg.data, dtype=np.uint8)
    row_bytes = int(msg.step)

    if encoding in ('16uc1', 'mono16'):
        if row_bytes < w * 2 or buf.size < h * row_bytes:
            return None
        rows = buf[: h * row_bytes].reshape((h, row_bytes))
        raw = rows[:, : w * 2].view(np.uint16).reshape((h, w))
        depth_m = raw.astype(np.float32) * 0.001
        depth_m[raw == 0] = np.nan
        return depth_m

    if encoding == '32fc1':
        if row_bytes < w * 4 or buf.size < h * row_bytes:
            return None
        rows = buf[: h * row_bytes].reshape((h, row_bytes))
        depth_m = rows[:, : w * 4].view(np.float32).reshape((h, w)).copy()
        depth_m[depth_m <= 0.0] = np.nan
        return depth_m

    return None


def bgr_to_imgmsg(bgr: np.ndarray, stamp, frame_id: str) -> Image:
    """Pack a BGR numpy image into sensor_msgs/Image without cv_bridge."""
    contiguous = np.ascontiguousarray(bgr, dtype=np.uint8)
    h, w = contiguous.shape[:2]
    msg = Image()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height = h
    msg.width = w
    msg.encoding = 'bgr8'
    msg.is_bigendian = 0
    msg.step = w * 3
    msg.data = contiguous.tobytes()
    return msg


class PersonFollowerNode(Node):
    """Subscribes to Gemini 305 RGB-D, locks onto a person, and drives chassis_driver."""

    def __init__(self) -> None:
        super().__init__('person_follower_node')

        # -------------------- Declare parameters --------------------
        color_topic = self.declare_parameter('color_topic', '/camera/color/image_raw').value
        depth_topic = self.declare_parameter('depth_topic', '/camera/depth/image_raw').value
        camera_info_topic = self.declare_parameter(
            'camera_info_topic', '/camera/color/camera_info'
        ).value
        self._fallback_hfov_deg = float(self.declare_parameter('fallback_hfov_deg', 94.0).value)
        self._fallback_vfov_deg = float(self.declare_parameter('fallback_vfov_deg', 68.0).value)
        self._image_timeout_s = float(self.declare_parameter('image_timeout_s', 0.5).value)

        cmd_vel_topic = self.declare_parameter('cmd_vel_topic', '/cmd_vel').value
        chassis_enable_srv = self.declare_parameter('chassis_enable_service', '/chassis/enable').value
        chassis_status_topic = self.declare_parameter('chassis_status_topic', '/chassis/status').value
        start_enabled = bool(self.declare_parameter('start_enabled', True).value)
        self._auto_enable_chassis = bool(self.declare_parameter('auto_enable_chassis', True).value)
        self._chassis_enable_retries = int(self.declare_parameter('chassis_enable_retries', 3).value)
        self._chassis_retry_interval_s = float(
            self.declare_parameter('chassis_enable_retry_interval_s', 1.0).value
        )
        control_rate_hz = float(self.declare_parameter('control_rate_hz', 20.0).value)

        # 默认引擎路径按 Jetson 用户名 jetson 配置；用户名不同请同步改 config/follower.yaml，
        # 或启动时用 model_path:=<实际路径> 覆盖。
        model_path = str(self.declare_parameter('model_path', '/home/jetson/models/yolo11n_fp16.engine').value)
        model_override = str(self.declare_parameter('model_path_override', '').value).strip()
        if model_override:
            model_path = model_override
        detector_backend = str(self.declare_parameter('detector_backend', 'auto').value)
        target_class_ids = list(self.declare_parameter('target_class_ids', [0]).value)
        input_size = int(self.declare_parameter('input_size', 640).value)
        conf_threshold = float(self.declare_parameter('conf_threshold', 0.40).value)
        nms_iou_threshold = float(self.declare_parameter('nms_iou_threshold', 0.45).value)
        min_box_height_px = int(self.declare_parameter('min_box_height_px', 60).value)

        self._publish_debug = bool(self.declare_parameter('publish_debug_image', True).value)
        debug_topic = self.declare_parameter('debug_image_topic', '/person_follower/debug_image').value
        status_topic = self.declare_parameter('status_topic', '/person_follower/status').value
        # 调试画面限帧 + 缩放：rviz2/rqt 订阅时，逐帧渲染并发布 848x480 BGR (1.2 MB)
        # 会把视觉线程拖到 3~12 FPS，直接影响实机跟随。默认 5 FPS + 0.5 倍缩放，
        # 肉眼观察足够；max_fps 设为 0 表示不限帧，scale 设为 1.0 表示原尺寸。
        self._debug_max_fps = float(self.declare_parameter('debug_image_max_fps', 5.0).value)
        self._debug_min_interval = (
            1.0 / self._debug_max_fps if self._debug_max_fps > 0.0 else 0.0
        )
        self._debug_scale = float(self.declare_parameter('debug_image_scale', 0.5).value)
        self._last_debug_pub = 0.0

        # -------------------- Build algorithm components --------------------
        self._detector = YoloPersonDetector(
            model_path=model_path,
            backend=detector_backend,
            input_size=input_size,
            target_class_ids=target_class_ids,
            conf_threshold=conf_threshold,
            nms_iou_threshold=nms_iou_threshold,
            min_box_height_px=min_box_height_px,
        )
        self.get_logger().info(
            'Loaded YOLO model %s using backend "%s" (classes=%s)'
            % (model_path, self._detector.active_backend, target_class_ids)
        )

        self._estimator = DistanceEstimator(
            min_valid_depth_m=float(self.declare_parameter('min_valid_depth_m', 0.15).value),
            max_reliable_depth_m=float(self.declare_parameter('max_reliable_depth_m', 2.00).value),
            min_depth_valid_ratio=float(self.declare_parameter('min_depth_valid_ratio', 0.15).value),
            max_depth_iqr_m=float(self.declare_parameter('max_depth_iqr_m', 0.45).value),
            assumed_person_height_m=float(self.declare_parameter('assumed_person_height_m', 1.70).value),
            assumed_person_width_m=float(self.declare_parameter('assumed_person_width_m', 0.45).value),
            distance_ema_alpha=float(self.declare_parameter('distance_ema_alpha', 0.35).value),
            bearing_ema_alpha=float(self.declare_parameter('bearing_ema_alpha', 0.40).value),
            enable_front_obstacle_stop=bool(
                self.declare_parameter('enable_front_obstacle_stop', True).value
            ),
            front_obstacle_stop_distance_m=float(
                self.declare_parameter('front_obstacle_stop_distance_m', 0.50).value
            ),
            front_obstacle_min_ratio=float(
                self.declare_parameter('front_obstacle_min_ratio', 0.08).value
            ),
        )

        self._tracker = PersonLockTracker(
            distance_estimator=self._estimator,
            lock_min_distance_m=float(self.declare_parameter('lock_min_distance_m', 0.65).value),
            lock_max_distance_m=float(self.declare_parameter('lock_max_distance_m', 2.80).value),
            lock_max_bearing_deg=float(self.declare_parameter('lock_max_bearing_deg', 22.0).value),
            lock_confirm_frames=int(self.declare_parameter('lock_confirm_frames', 5).value),
            lost_coast_timeout_s=float(self.declare_parameter('lost_coast_timeout_s', 0.90).value),
            reacquire_timeout_s=float(self.declare_parameter('reacquire_timeout_s', 15.0).value),
            appearance_weight=float(self.declare_parameter('appearance_weight', 0.45).value),
            reacquire_appearance_threshold=float(
                self.declare_parameter('reacquire_appearance_threshold', 0.58).value
            ),
        )

        self._controller = FollowController(
            target_distance_m=float(self.declare_parameter('target_distance_m', 1.25).value),
            distance_deadband_m=float(self.declare_parameter('distance_deadband_m', 0.15).value),
            stop_distance_m=float(self.declare_parameter('stop_distance_m', 0.70).value),
            bearing_deadband_deg=float(self.declare_parameter('bearing_deadband_deg', 4.0).value),
            allow_reverse=bool(self.declare_parameter('allow_reverse', False).value),
            reverse_trigger_distance_m=float(
                self.declare_parameter('reverse_trigger_distance_m', 0.50).value
            ),
            kp_linear=float(self.declare_parameter('kp_linear', 0.65).value),
            kd_linear=float(self.declare_parameter('kd_linear', 0.08).value),
            kp_angular=float(self.declare_parameter('kp_angular', 1.35).value),
            kd_angular=float(self.declare_parameter('kd_angular', 0.12).value),
            max_linear_speed=float(self.declare_parameter('max_linear_speed', 0.60).value),
            max_reverse_speed=float(self.declare_parameter('max_reverse_speed', 0.15).value),
            max_angular_speed=float(self.declare_parameter('max_angular_speed', 0.80).value),
            max_linear_accel=float(self.declare_parameter('max_linear_accel', 0.45).value),
            max_linear_decel=float(self.declare_parameter('max_linear_decel', 1.00).value),
            max_angular_accel=float(self.declare_parameter('max_angular_accel', 1.50).value),
            turn_slowdown_angle_deg=float(self.declare_parameter('turn_slowdown_angle_deg', 35.0).value),
            search_turn_on_loss=bool(self.declare_parameter('search_turn_on_loss', True).value),
            search_turn_speed_rad_s=float(self.declare_parameter('search_turn_speed_rad_s', 0.25).value),
        )

        # -------------------- Shared state between vision thread & control timer --------------------
        self._state_lock = threading.Lock()
        self._frame_lock = threading.Lock()
        self._frame_event = threading.Event()
        self._stop_event = threading.Event()

        self._latest_color: Optional[Tuple[np.ndarray, object, str, float]] = None
        self._latest_depth: Optional[Tuple[np.ndarray, float]] = None
        self._intrinsics: Optional[CameraIntrinsics] = None
        self._last_color_time: Optional[float] = None
        self._latest_track: Optional[TrackUpdate] = None
        self._latest_cmd = VelocityCommand()
        self._vision_fps = 0.0

        # Chassis enable state machine (non-blocking async service client)
        self._chassis_armed_known: Optional[bool] = None
        self._chassis_enable_needed = False
        self._chassis_enable_attempts = 0
        self._chassis_enable_next_try = 0.0
        self._chassis_enable_future = None

        # -------------------- ROS 2 publishers, subscribers, services --------------------
        cmd_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._cmd_pub = self.create_publisher(Twist, cmd_vel_topic, cmd_qos)
        self._status_pub = self.create_publisher(String, status_topic, 10)
        self._debug_pub = (
            self.create_publisher(Image, debug_topic, qos_profile_sensor_data)
            if self._publish_debug
            else None
        )

        self._color_sub = self.create_subscription(
            Image, color_topic, self._on_color, qos_profile_sensor_data
        )
        self._depth_sub = self.create_subscription(
            Image, depth_topic, self._on_depth, qos_profile_sensor_data
        )
        self._info_sub = self.create_subscription(
            CameraInfo, camera_info_topic, self._on_camera_info, qos_profile_sensor_data
        )

        if _HAS_CHASSIS_INTERFACES:
            self._chassis_status_sub = self.create_subscription(
                ChassisStatus, chassis_status_topic, self._on_chassis_status, 10
            )
        else:
            self._chassis_status_sub = None
            self.get_logger().info(
                'chassis_interfaces not found; running without /chassis/status subscription.'
            )

        self._chassis_enable_client = self.create_client(SetBool, chassis_enable_srv)
        self._enable_srv = self.create_service(
            SetBool, '/person_follower/enable', self._on_enable_service
        )
        self._relock_srv = self.create_service(
            Trigger, '/person_follower/relock', self._on_relock_service
        )

        # Start enabled if configured.
        self._set_follower_enabled(start_enabled)

        # Background vision inference thread keeps 20 Hz /cmd_vel timer jitter-free.
        self._vision_thread = threading.Thread(
            target=self._vision_loop, name='person_follower_vision', daemon=True
        )
        self._vision_thread.start()

        self._last_control_tick = time.monotonic()
        self._last_status_pub = 0.0
        period = 1.0 / max(4.0, control_rate_hz)
        self._control_timer = self.create_timer(period, self._on_control_tick)

        self.get_logger().info(
            'person_follower_node ready (color=%s, depth=%s, cmd_vel=%s, start_enabled=%s)'
            % (color_topic, depth_topic, cmd_vel_topic, start_enabled)
        )

    # -------------------- Subscribers --------------------

    def _on_camera_info(self, msg: CameraInfo) -> None:
        if len(msg.k) < 9 or msg.k[0] <= 1e-6 or msg.k[4] <= 1e-6:
            return
        intr = CameraIntrinsics(
            width=int(msg.width),
            height=int(msg.height),
            fx=float(msg.k[0]),
            fy=float(msg.k[4]),
            cx=float(msg.k[2]),
            cy=float(msg.k[5]),
        )
        with self._frame_lock:
            self._intrinsics = intr

    def _on_depth(self, msg: Image) -> None:
        depth_m = imgmsg_to_depth_m(msg)
        if depth_m is None:
            return
        now = time.monotonic()
        with self._frame_lock:
            self._latest_depth = (depth_m, now)

    def _on_color(self, msg: Image) -> None:
        bgr = imgmsg_to_bgr(msg)
        if bgr is None:
            return
        now = time.monotonic()
        with self._frame_lock:
            self._latest_color = (bgr, msg.header.stamp, msg.header.frame_id, now)
            self._last_color_time = now
        self._frame_event.set()

    def _on_chassis_status(self, msg) -> None:
        self._chassis_armed_known = bool(msg.armed)

    # -------------------- Services --------------------

    def _set_follower_enabled(self, enabled: bool) -> None:
        with self._state_lock:
            self._tracker.set_enabled(enabled)
            if not enabled:
                self._controller.reset()
                self._latest_track = None
        if enabled and self._auto_enable_chassis:
            self._chassis_enable_needed = True
            self._chassis_enable_attempts = 0
            self._chassis_enable_next_try = 0.0
        elif not enabled:
            self._chassis_enable_needed = False

    def _on_enable_service(self, request: SetBool.Request, response: SetBool.Response):
        enable = bool(request.data)
        self._set_follower_enabled(enable)
        if not enable:
            self._publish_twist(0.0, 0.0)
        response.success = True
        response.message = 'Person following enabled (searching)' if enable else 'Person following stopped'
        self.get_logger().info(response.message)
        return response

    def _on_relock_service(self, _request: Trigger.Request, response: Trigger.Response):
        with self._state_lock:
            self._tracker.request_relock()
            self._controller.reset()
            self._latest_track = None
        response.success = True
        response.message = 'Cleared locked target; searching for person in front'
        self.get_logger().info(response.message)
        return response

    # -------------------- Async /chassis/enable with retry --------------------

    def _step_chassis_enable(self, now: float) -> None:
        if not self._auto_enable_chassis or not self._chassis_enable_needed:
            return

        # If status topic confirms already armed, we are done.
        if self._chassis_armed_known is True:
            self._chassis_enable_needed = False
            return

        if self._chassis_enable_future is not None:
            if not self._chassis_enable_future.done():
                return
            try:
                res = self._chassis_enable_future.result()
                if res is not None and res.success:
                    self.get_logger().info('Chassis armed: %s' % res.message)
                    self._chassis_enable_needed = False
                    self._chassis_enable_future = None
                    return
                msg = res.message if res is not None else 'no response'
                self.get_logger().warn('Chassis enable attempt failed: %s' % msg)
            except Exception as exc:
                self.get_logger().warn('Chassis enable call exception: %s' % exc)
            self._chassis_enable_future = None
            self._chassis_enable_next_try = now + self._chassis_retry_interval_s

        if self._chassis_enable_attempts >= self._chassis_enable_retries:
            self.get_logger().error(
                'Failed to enable chassis after %d attempts; check STM32/USB-CAN link.'
                % self._chassis_enable_retries
            )
            self._chassis_enable_needed = False
            return

        if now < self._chassis_enable_next_try:
            return

        if not self._chassis_enable_client.service_is_ready():
            self._chassis_enable_next_try = now + self._chassis_retry_interval_s
            return

        req = SetBool.Request()
        req.data = True
        self._chassis_enable_attempts += 1
        self.get_logger().info(
            'Calling /chassis/enable (attempt %d/%d)...'
            % (self._chassis_enable_attempts, self._chassis_enable_retries)
        )
        self._chassis_enable_future = self._chassis_enable_client.call_async(req)

    # -------------------- Background Vision Loop --------------------

    def _vision_loop(self) -> None:
        last_frame_t: Optional[float] = None
        while not self._stop_event.is_set():
            triggered = self._frame_event.wait(timeout=0.2)
            if not triggered or self._stop_event.is_set():
                continue
            self._frame_event.clear()

            with self._frame_lock:
                color_pkg = self._latest_color
                depth_pkg = self._latest_depth
                intr = self._intrinsics

            if color_pkg is None:
                continue
            bgr, stamp, frame_id, color_t = color_pkg

            depth_m = None
            if depth_pkg is not None and abs(color_t - depth_pkg[1]) <= 0.35:
                depth_m = depth_pkg[0]

            if intr is None or intr.width != bgr.shape[1] or intr.height != bgr.shape[0]:
                intr = CameraIntrinsics.from_fov(
                    bgr.shape[1], bgr.shape[0], self._fallback_hfov_deg, self._fallback_vfov_deg
                )

            t0 = time.monotonic()
            try:
                detections = self._detector.detect(bgr)
            except Exception as exc:
                self.get_logger().error('Detector inference failed: %s' % exc)
                continue

            now = time.monotonic()
            with self._state_lock:
                track = self._tracker.update(bgr, depth_m, detections, intr, now)
                self._latest_track = track
                cmd_snapshot = self._latest_cmd

            if last_frame_t is not None:
                dt = now - last_frame_t
                if dt > 1e-3:
                    inst_fps = 1.0 / dt
                    self._vision_fps = (
                        inst_fps if self._vision_fps <= 0.0 else 0.85 * self._vision_fps + 0.15 * inst_fps
                    )
            last_frame_t = now

            if self._debug_pub is not None and self._debug_pub.get_subscription_count() > 0:
                if self._debug_min_interval <= 0.0 or (
                    now - self._last_debug_pub >= self._debug_min_interval
                ):
                    self._last_debug_pub = now
                    vis = render_debug_frame(bgr, detections, track, cmd_snapshot, fps=self._vision_fps)
                    if 0.0 < self._debug_scale < 0.999:
                        vis = cv2.resize(
                            vis,
                            (int(vis.shape[1] * self._debug_scale), int(vis.shape[0] * self._debug_scale)),
                            interpolation=cv2.INTER_AREA,
                        )
                    self._debug_pub.publish(bgr_to_imgmsg(vis, stamp, frame_id))
            _ = t0

    # -------------------- 20 Hz Control Timer --------------------

    def _publish_twist(self, linear_x: float, angular_z: float) -> None:
        twist = Twist()
        twist.linear.x = float(linear_x)
        twist.angular.z = float(angular_z)
        self._cmd_pub.publish(twist)

    def _on_control_tick(self) -> None:
        now = time.monotonic()
        dt = now - self._last_control_tick
        self._last_control_tick = now

        self._step_chassis_enable(now)

        with self._frame_lock:
            last_img = self._last_color_time
        image_fresh = last_img is not None and (now - last_img) <= self._image_timeout_s

        with self._state_lock:
            enabled = self._tracker.enabled
            track = self._latest_track
            cmd = self._controller.compute(track, dt=dt, image_fresh=image_fresh)
            self._latest_cmd = cmd

        # Always keep publishing /cmd_vel while enabled so chassis_driver's 0.25 s watchdog stays fed.
        if enabled:
            self._publish_twist(cmd.linear_x, cmd.angular_z)

        if now - self._last_status_pub >= 0.2:
            self._last_status_pub = now
            self._publish_status(track, cmd, image_fresh)

    def _publish_status(
        self,
        track: Optional[TrackUpdate],
        cmd: VelocityCommand,
        image_fresh: bool,
    ) -> None:
        est = track.locked_distance if track is not None else None
        payload = {
            'state': track.state.value if track is not None else FollowerState.IDLE.value,
            'track_id': track.locked_track_id if track is not None else None,
            'distance_m': round(est.distance_m, 3) if (est and est.distance_m is not None) else None,
            'distance_source': est.source.value if est is not None else 'none',
            'bearing_deg': round(math.degrees(est.bearing_rad), 1) if est is not None else None,
            'obstacle_too_close': bool(est.obstacle_too_close) if est is not None else False,
            'linear_x': round(cmd.linear_x, 3),
            'angular_z': round(cmd.angular_z, 3),
            'reason': cmd.reason,
            'detail': track.detail if track is not None else 'idle',
            'image_fresh': image_fresh,
            'vision_fps': round(self._vision_fps, 1),
            'chassis_armed': self._chassis_armed_known,
        }
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self._status_pub.publish(msg)

    def shutdown_safely(self) -> None:
        """Stop background thread, zero velocity, and close detector cleanly."""
        self._stop_event.set()
        self._frame_event.set()
        if self._vision_thread.is_alive():
            self._vision_thread.join(timeout=1.5)
        try:
            self._publish_twist(0.0, 0.0)
        except Exception:
            pass
        self._detector.close()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = PersonFollowerNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.shutdown_safely()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
