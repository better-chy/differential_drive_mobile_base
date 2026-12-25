"""Private follower session. Only the owning web gateway may forward its commands."""
import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

clock = time.monotonic
FULL_SPEED = 1.50
FOLLOW_SPEED = 1.10
LIMITS = dict(speed=(.02, FOLLOW_SPEED), distance=(1., 2.), turn=(.1, .6))
BASE = '/chassis_web/follow/'
QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


def validate(values):
    if not isinstance(values, dict) or set(values) != set(LIMITS):
        raise ValueError('参数不完整')
    for key, (lo, hi) in LIMITS.items():
        v = values[key]
        if type(v) not in (float, int) or not lo <= v <= hi:
            raise ValueError('参数超出范围')


def config(token):
    share = Path(get_package_share_directory('person_follower'))
    cfg = yaml.safe_load((share / 'config/follower.yaml').read_text())
    p = cfg['person_follower_node']['ros__parameters']
    prefix = BASE + token
    p.update(start_enabled=False, auto_enable_chassis=False, chassis_enable_service=prefix+'/unused',
             cmd_vel_topic=prefix+'/velocity', status_topic=prefix+'/status',
             debug_image_topic=prefix+'/debug', publish_debug_image=True,
             debug_image_max_fps=5.0, debug_image_scale=.5,
             conf_threshold=.30, kp_linear=1.20, max_linear_accel=.80,
             max_linear_decel=1.50, max_linear_speed=FOLLOW_SPEED, allow_reverse=False)
    return {'chassis_web_vision': cfg['person_follower_node']}


def jpeg(msg, kind):
    channels = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4}[msg.encoding.lower()]
    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    a = a[:, :msg.width * channels].reshape(msg.height, msg.width, channels)
    if msg.width > 424:
        a = cv2.resize(a, (424, round(msg.height * 424 / msg.width)), interpolation=cv2.INTER_AREA)
    a = a[:, :, :3]
    if msg.encoding.lower().startswith('rgb'):
        a = a[:, :, ::-1]
    ok, buf = cv2.imencode('.jpg', a, [cv2.IMWRITE_JPEG_QUALITY, 68])
    if not ok:
        raise ValueError('JPEG')
    return bytes([kind]) + buf.tobytes()


class Vision:
    def __init__(self, node, sim):
        self.node, self.sim = node, sim
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.proc = self.tmp = None
        self.subs = []
        self.frames = [None, None]
        self.info = {}
        self.ending = 0
        self.job = [None, None]

        self.sessions = None
        self.session = ''
        self.retry = clock() + 1
        self.ready = False

        self.reset_photos()

    def reset_photos(self):
        self.preview_id = ''
        self.photos = {}
        self.photo_error = ''
        self.photo_request = None

    def capture(self, side):
        if self.photo_request or side not in ('front', 'back'):
            return
        if side == 'back' and 'front' not in self.photos:
            return
        if side == 'front':
            self.photos.clear()
        else:
            self.photos.pop('back', None)
        self.photo_error = ''
        self.photo_request = [os.urandom(8).hex(), side]
        self.notify()

    def begin(self, values, following=False):
        validate(values)
        if not self.warm(clock()):
            raise ValueError('相机和模型尚未就绪')
        if following:
            if not self.session or self.photo_request or set(self.photos) != {'front', 'back'}:
                raise ValueError('请先拍摄正面和背面')
            self.preview_id = self.session
        else:
            self.reset_photos()
        self.session, self.values = os.urandom(12).hex(), values
        self.v = self.w = self.cmd_t = 0
        self.info = {}
        self.notify()

    def notify(self):
        payload = [self.session, self.values, self.preview_id, self.photo_request]
        self.sessions.publish(String(data=json.dumps(payload)))
        self.next_notify = clock() + .2

    def park(self):
        self.reset_photos()
        if self.session:
            self.session, self.values = '', {}
            self.v = self.w = self.cmd_t = 0
            self.frames, self.job = [None, None], [None, None]
            try:
                self.notify()
            except Exception as exc:
                # A worker failure must never interrupt the gateway's stop path.
                self.node.get_logger().error(str(exc))
                self.stop()

    def launch(self):
        if self.proc:
            raise ValueError('上次启动尚未退出')
        if self.sim and os.environ.get('ROS_DOMAIN_ID') != '94':
            raise ValueError('模拟域错误')
        cfg = config('s' + os.urandom(6).hex())
        p = cfg['chassis_web_vision']['ros__parameters']
        self.frames, self.info, self.job = [None, None], {}, [None, None]
        self.t = [0., 0.]
        self.received = [0., 0.]
        self.stamps = [None, None]
        self.status_t = self.cmd_t = self.ending = 0
        self.v = self.w = 0.
        if not (self.sim and os.environ.get('WEB_FAKE_CAMERA') == '1') and self.node.count_publishers(p['color_topic']):
            raise ValueError('已有相机发布端')
        self.tmp = tempfile.TemporaryDirectory(prefix='web-follow-')
        try:
            path = Path(self.tmp.name) / 'session.yaml'
            path.write_text(yaml.safe_dump(cfg))
            topic = p['cmd_vel_topic']
            self.sessions = self.node.create_publisher(String, topic+'/session', 1)
            self.subs.append(self.node.create_subscription(String, topic+'/result', self.command, 1))
            for typ, key, cb, qos in (
                (String, 'status_topic', self.status, 1),
                (Image, 'color_topic', lambda m: self.frame(0, m), QOS),
                (Image, 'debug_image_topic', lambda m: self.frame(1, m), QOS)):
                self.subs.append(self.node.create_subscription(typ, p[key], cb, qos))
            args = [sys.executable, '-u', str(Path(__file__).with_name('web_vision.py')),
                    str(path), topic.rsplit('/', 1)[0]]
            self.deadline = clock() + 40
            if self.sim and os.environ.get('WEB_FAKE_CAMERA') == '1':
                args.append('--no-camera')
            self.proc = subprocess.Popen(args, start_new_session=True, stdin=subprocess.DEVNULL)
        except Exception:
            self.clear()
            raise

    def status(self, msg):
        try:
            obj = json.loads(msg.data)
            if obj.get('image_fresh') is True:
                self.status_t = clock()
            else:
                self.status_t = 0
            self.info = {k:obj.get(k) for k in ('state','distance_m','bearing_deg','vision_fps',
                                                 'track_id','obstacle_too_close','reason','detail')}
        except (ValueError, AttributeError):
            self.status_t = 0

    def command(self, msg):
        session, v, w, receipt = json.loads(msg.data)
        if not self.session or session != self.session:
            return
        if receipt and self.photo_request == receipt[:2]:
            request, side, thumbnail, self.photo_error = receipt
            if thumbnail:
                self.photos[side] = (request, thumbnail)
            self.photo_request = None
            self.notify()
        if math.isfinite(v) and math.isfinite(w):
            self.v = min(max(v, 0.), self.values['speed'])
            self.w = math.copysign(min(abs(w), self.values['turn']), w)
            self.cmd_t = clock()
        else:
            self.cmd_t = 0

    def frame(self, i, msg):
        now = clock()
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if stamp == self.stamps[i]:
            return
        # Track ROS frame progress independently of preview sampling and JPEG work.
        self.received[i], self.stamps[i] = now, stamp
        if not self.session or now - self.t[i] < .16:
            return
        task = self.job[i]
        if task and not task.done():
            return
        self.t[i] = now
        self.job[i] = self.pool.submit(jpeg, msg, i)

    def stale(self, now, idle=False):
        checks = (("跟随速度", self.cmd_t, .2), ("识别状态", self.status_t, .65),
                  ("相机原图", self.received[0], .5), ("识别图", self.received[1], .6))
        for name, stamp, ttl in (checks[1:] if idle else checks):
            if not stamp or now-stamp >= ttl:
                return name + ("超时 %.2fs" % (now-stamp) if stamp else "未就绪")
        return ""

    def warm(self, now):
        return bool(self.proc and not self.ending and self.proc.poll() is None
                    and not self.stale(now, idle=True) and self.sessions.get_subscription_count())

    def maintain(self, now):
        # Only called while parked. A restarted worker never resumes a session.
        if not self.proc and now >= self.retry:
            self.retry = now + 5
            if 'person_follower_node' in self.node.get_node_names():
                return
            try:
                self.launch()
            except Exception as exc:
                self.node.get_logger().error(str(exc))
        if self.proc and not self.ending:
            if self.warm(now):
                if not self.ready:
                    self.node.get_logger().info('相机与识别模型预热完成')
                self.ready = True
                self.deadline = now + 6
            elif self.proc.poll() is not None or now > self.deadline:
                self.node.get_logger().warn('视觉进程异常，停车状态下重新预热')
                self.stop()

    def fresh(self, now):
        return self.proc and self.proc.poll() is None and not self.stale(now)

    def poll(self, now):
        if not self.proc:
            return
        if self.session and (not self.cmd_t or self.photo_request) and now >= self.next_notify:
            self.notify()
        for i, task in enumerate(self.job):
            if task and task.done():
                if not task.exception():
                    self.frames[i] = (self.t[i], task.result())
                self.job[i] = None
        if self.ending:
            self.proc.poll()
            try:
                elapsed = now - self.ending
                sig = signal.SIGKILL if elapsed > 6 else signal.SIGTERM if elapsed > 4 else 0
                os.killpg(self.proc.pid, sig)
            except ProcessLookupError:
                self.clear()

    def stop(self):
        if self.proc and not self.ending:
            self.ending = clock()
            try:
                # The worker shuts down CUDA and the camera launch process.
                self.proc.send_signal(signal.SIGINT)
            except ProcessLookupError:
                self.clear()

    def clear(self):
        self.ready = False
        self.retry = clock() + 3
        if self.sessions is not None:
            self.node.destroy_publisher(self.sessions)
            self.sessions = None
        for sub in self.subs:
            self.node.destroy_subscription(sub)
        self.subs.clear()
        self.frames, self.info = [None, None], {}
        self.tmp.cleanup()
        self.tmp = self.proc = None
        self.ending = 0

