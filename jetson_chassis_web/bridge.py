"""Single-owner ROS 2 teleoperation gateway. Run with the chassis overlay sourced."""
import asyncio
import glob
import json
import math
import os
import signal
import secrets
import socket
from follow import Vision, FULL_SPEED
import sys
import time
from http import HTTPStatus
from pathlib import Path

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool
from chassis_interfaces.msg import ChassisStatus

ROOT = Path(__file__).resolve().parent
_WHEEL = glob.glob(str(ROOT / 'vendor/websockets-*.whl'))
if not _WHEEL:
    raise SystemExit("vendor/websockets-*.whl 缺失，无法启动")
sys.path.insert(0, _WHEEL[0])
from websockets.legacy.server import serve
from websockets.exceptions import ConnectionClosed

clock = time.monotonic
SIM = os.environ.get("CHASSIS_TEST") == "1"
HOST, PORT = ("127.0.0.1", 18080) if SIM else ("10.42.0.1", 8080)
AUTHORITY = f"{HOST}:{PORT}"
# Keep in sync with chassis_driver/config/chassis.yaml:
#   max_linear_speed -> MAX_WHEEL_SPEED, track_width / 2 -> HALF_TRACK.
HALF_TRACK = 0.225       # m
FILES = {"/": ("index.html", "text/html"), "/ui.js": ("ui.js", "text/javascript"),
         "/ui.css": ("ui.css", "text/css")}
CLIENTS = set()
AUTO = ("starting", "preview", "auto_arm", "following")


async def page(path, headers):
    def response(code, data=b"", mime="text/plain"):
        return HTTPStatus(code), [
            ("Content-Type", mime + "; charset=utf-8"), ("Cache-Control", "no-store"),
            ("X-Frame-Options", "DENY"), ("X-Content-Type-Options", "nosniff"),
            ("Content-Security-Policy", "default-src 'self'; img-src 'self' blob: data:; style-src 'self' 'unsafe-inline'; "
             "connect-src 'self' ws://" + AUTHORITY + "; frame-ancestors 'none'; base-uri 'none'")], data
    if headers.get("Host") != AUTHORITY:
        # Only a plain HTTP probe may redirect. Never upgrade a foreign Host.
        if "Upgrade" not in headers and not path.startswith(("/ws", "/video")):
            return HTTPStatus.FOUND, [("Location", "http://" + AUTHORITY + "/"),
                                      ("Cache-Control", "no-store")], b""
        return response(403)
    if path in ("/ws", "/video") and headers.get("Origin") == "http://" + AUTHORITY:
        if len(CLIENTS) >= 10:
            return response(503)
        return None
    if path in FILES:
        name, mime = FILES[path]
        return response(200, (ROOT / name).read_bytes(), mime)
    return response(404)


class Drive(Node):
    def __init__(self):
        super().__init__("chassis_web")
        self.cmd = self.create_publisher(Twist, "cmd_vel", 1)
        self.enable = self.create_client(SetBool, "chassis/enable")
        self.create_subscription(ChassisStatus, "chassis/status", self.status, 1)
        self.owner = self.msg = self.pending = None
        self.last = self.rx = self.idle = self.start = 0
        self.phase = "locked"
        self.note = ""
        self.v = self.w = 0.0
        self.vision = Vision(self, SIM)
        self.next_check = self.next_cmd = 0
        self.busy = False
        self.stale_since = None

    def status(self, msg):
        self.msg, self.rx = msg, clock()
        if self.phase in ("active","following") and (not msg.armed or not msg.stm32_online or msg.stm32_state != 1):
            self.stop("底盘已解除使能，请检查 CAN 和控制器")
        elif self.phase in ("locked","starting","preview") and msg.armed:
            self.stop("已请求解除意外使能")

    def ready(self):
        # >= 1：导航/键盘遥控等同时订阅 cmd_vel 时，网页仍应可用
        return clock() - self.rx < .32 and self.enable.service_is_ready() and self.cmd.get_subscription_count() >= 1

    def velocity(self, v, w):
        msg = Twist()
        msg.linear.x, msg.angular.z = self.v, self.w = float(v), float(w)
        self.cmd.publish(msg)

    def stop(self, reason=""):
        self.vision.park()
        if self.phase == "stopping":
            # 已在停车流程中：仍补发零速，防止停车期间又被下发过速度
            self.velocity(0, 0)
            if reason:
                self.note = reason
            return
        self.owner = None
        self.note = reason
        self.velocity(0, 0)
        self.phase, self.start = "stopping", clock()
        self.get_logger().warn("停车：%s" % (reason or "未注明原因"))
        try:
            self.pending = self.enable.call_async(SetBool.Request(data=False))
        except Exception as error:  # 服务不可用时仍要回到 locked，不能卡在 stopping
            self.get_logger().error("解除使能请求失败：%s" % error)
            self.pending = None

    def command(self, ws, msg):
        now = clock()
        op = msg["op"]
        if op == "stop":
            self.stop("已请求停车")
            return
        if self.phase == "following":
            return  # autonomous after successful arm; no phone heartbeat needed
        if op == "release" and self.owner is ws and self.phase == "active":
            self.velocity(0, 0)
            return
        passive = self.phase in ("starting", "preview")
        if not 0 <= now - msg["stamp"] < (.45 if passive and op=="hold" else .20) or msg["stamp"] not in ws.stamps:
            if passive and op=="hold":
                return
            if self.owner is ws:
                self.stop("网络延迟过高，已锁定")
            return
        if op in ("capture", "follow"):
            if self.phase != "preview" or self.owner is not ws:
                if self.phase == "locked":
                    self.note = "请先预览并拍摄正面和背面"
                return
            if not self.vision.fresh(now):
                return
            if op == "capture":
                self.note = ""
                self.vision.capture(msg.get("side"))
                return
            if self.ready() and not self.msg.armed:
                try:
                    self.vision.begin(msg.get("values", self.vision.values), following=True)
                except ValueError as exc:
                    self.note = str(exc)
                    return
                self.note = ""
                self.preview_only = False
                self.phase, self.start, self.last = "starting", now, now
            return
        if op in ("preview","arm"):
            if self.phase != "locked":
                return
            if self.count_publishers('/cmd_vel') != 1 or 'person_follower_node' in self.get_node_names():
                self.note = "已有跟随节点或其他速度发布端，请先关闭"
                return
            if op != "preview" and (not self.ready() or self.msg.armed):
                return
            if op != "arm":
                try:
                    self.vision.begin(msg.get("values"))
                except Exception as exc:
                    self.note = "启动失败，请检查参数或 ROS 日志"
                    self.get_logger().error(str(exc))
                    return
                self.owner, self.phase, self.last, self.start = ws, "starting", clock(), clock()
                self.preview_only, self.note = op == "preview", ""
                return
            self.owner, self.phase, self.last, self.start = ws, "arming", now, now
            self.note = ""
            self.pending = self.enable.call_async(SetBool.Request(data=True))
            return
        if self.owner is not ws or op != "hold":
            return
        if now - self.last >= (1.0 if passive else .25):
            self.stop("控制心跳超时，已锁定")
            return
        self.last = now
        if self.phase != "active":
            return
        x, y, limit = msg["x"], msg["y"], msg["limit"]
        if not all(type(z) in (float, int) and math.isfinite(z) and abs(z) <= 1 for z in (x, y)) or limit not in (25,50,100):
            raise ValueError("invalid joystick")
        if not self.ready() or not self.msg.armed:
            self.stop("底盘通信中断")
            return
        scale = limit / 100 / max(1.0, abs(x) + abs(y))
        # Keep the original steering sensitivity independent of top speed.
        angular = -x * .32 * scale / HALF_TRACK
        if x or y:
            self.idle = now
        self.velocity(y * FULL_SPEED * scale, max(-.6, min(.6, angular)))

    def settled(self):
        """pending 可能为 None（服务调用抛异常），统一判空避免 AttributeError。"""
        return self.pending is None or self.pending.done()

    def tick(self):
        now = clock()
        vision = self.vision
        vision.poll(now)
        if now >= self.next_check:
            self.next_check = now + .2
            self.busy = self.count_publishers('/cmd_vel') > 1
            if self.phase == "locked" and not self.busy:
                vision.maintain(now)
        if (self.owner or self.phase == "following") and self.busy:
            self.stop("检测到其他速度发布端，已停止")
        if self.owner and now - self.last >= (1.0 if self.phase in ("starting","preview") else .25):
            self.stop("控制心跳超时，已锁定")
        if self.phase in AUTO:
            if vision.proc.poll() is not None:
                self.stop("跟随进程已退出，请检查相机和模型")
            elif self.phase == "starting":
                if vision.fresh(now) and now - self.last < .25:
                    if self.preview_only:
                        self.phase = "preview"
                    elif self.ready() and not self.msg.armed and self.count_publishers('/cmd_vel') == 1:
                        self.phase, self.start = "auto_arm", now
                        self.pending = self.enable.call_async(SetBool.Request(data=True))
                    else:
                        self.stop("底盘未就绪")
                elif now - self.start > 3:
                    self.stop("跟随启动超时，请检查相机与模型")
            elif not vision.fresh(now):
                reason = vision.stale(now)
                if self.phase == "following" and self.ready() and self.msg.armed:
                    # A brief local dropout must never repeat the previous velocity.
                    if self.stale_since is None:
                        self.stale_since = now
                        self.get_logger().warn("暂停跟随：" + reason)
                    self.note = "已暂停 · " + reason
                    if now >= self.next_cmd:
                        self.velocity(0, 0)
                        self.next_cmd = now + .045
                    if now - self.stale_since >= 1.0:
                        self.stop(reason + "，请重新启动")
                else:
                    self.stop(reason)
            elif self.phase == "following" and now >= self.next_cmd:
                if self.ready() and self.msg.armed:
                    if self.stale_since is not None:
                        self.stale_since, self.note = None, ""
                        self.get_logger().info("本机数据恢复")
                    self.velocity(vision.v, vision.w)
                    self.next_cmd = now + .045
                else:
                    self.stop("底盘通信中断")
        if self.phase == "active":
            if not self.ready() or now - self.idle > 15:
                self.stop("连接中断或空闲超时，已锁定")
        if self.phase in ("arming","auto_arm"):
            if self.settled() and self.pending is not None:
                reply = self.pending.result()
                if not reply.success:
                    self.stop("使能失败 • " + reply.message[:85])
                elif self.ready() and self.msg.armed and self.msg.stm32_online and self.msg.stm32_state == 1:
                    self.phase, self.idle = ("active" if self.phase == "arming" else "following"), now
                    if self.phase == "following":
                        self.owner = self.stale_since = None
                        self.get_logger().info("自动跟随已独立运行")
                    self.velocity(0, 0)
            if self.phase in ("arming","auto_arm") and now - self.start > 2.6:
                self.stop("未收到底盘使能确认")
        # The service reply can precede the first disarmed telemetry sample.
        stopped = self.rx > self.start and self.msg is not None and not self.msg.armed
        if self.phase == "stopping" and ((self.settled() and stopped) or now - self.start > 3.5):
            if not stopped or self.pending is None or not self.pending.done() or not self.pending.result().success:
                self.note = "未收到停车确认，请检查底盘"
            elif self.note == "已请求停车":
                self.note = "已解除使能"
            self.phase, self.pending = "locked", None

    def snapshot(self, ws):
        now = clock()
        ws.stamps = (ws.stamps + [now])[-5:]
        fresh = self.msg is not None and now - self.rx < .32
        speed = None
        if fresh and self.msg.odom_valid and self.msg.wheel_valid_mask == 15:
            speed = [z / 10 for z in self.msg.wheel_speed_tenths_rpm]
        enrollment = None
        if self.phase == "preview" and self.owner is ws:
            shots = self.vision.photos
            versions = {side: item[0] for side, item in shots.items()}
            enrollment = dict(shots=versions, error=self.vision.photo_error,
                              pending=bool(self.vision.photo_request))
            if ws.photo_versions != versions:
                enrollment["images"] = {side: item[1] for side, item in shots.items()}
                ws.photo_versions = versions
        return dict(enrollment=enrollment, stamp=now, phase=self.phase, mine=self.owner is ws,
                    ready=self.ready(), online=fresh and self.msg.stm32_online,
                    note=self.note, speed=speed, v=self.v, w=self.w,
                    sim=SIM, fullSpeed=FULL_SPEED, busy=self.busy, warm=self.vision.warm(now),
                    worker=self.vision.proc.pid if SIM and self.vision.proc else None,
                    video=ws.token if self.phase in AUTO else None,
                    tracking=self.vision.info if self.phase in AUTO else {},
                    values=self.vision.values if self.phase in AUTO else None)


async def stream(ws):
    # Keep JPEG traffic off the control heartbeat connection.
    try:
        token = await asyncio.wait_for(ws.recv(), 3)
        peer = next((c for c in CLIENTS if c.token == token
                     and c.remote_address[0] == ws.remote_address[0]), None)
        sent = [0., 0.]
        while peer in CLIENTS and drive.phase in AUTO and not ws.closed:
            for i, frame in enumerate(drive.vision.frames):
                if frame and frame[0] > sent[i]:
                    await asyncio.wait_for(ws.send(frame[1]), .6)
                    sent[i] = frame[0]
            await asyncio.sleep(.06)
    except (asyncio.TimeoutError, ConnectionClosed):
        pass


async def client(ws):
    if not SIM and not ws.remote_address[0].startswith("10.42.0."):
        return await ws.close()
    if ws.path == "/video":
        return await stream(ws)
    ws.token = secrets.token_urlsafe(24)
    ws.stamps = []
    ws.photo_versions = {}
    CLIENTS.add(ws)

    async def push():
        while True:
            await ws.send(json.dumps(drive.snapshot(ws)))
            await asyncio.sleep(.075)

    task = asyncio.create_task(push())
    try:
        async for raw in ws:
            msg = json.loads(raw)
            drive.command(ws, msg)
    except (ValueError, TypeError, KeyError, OverflowError, ConnectionClosed):
        pass
    finally:
        if drive.owner is ws:
            drive.stop("控制端已断开")
        CLIENTS.discard(ws)
        task.cancel()
        await asyncio.gather(task, return_exceptions=True)


async def main():
    global drive
    rclpy.init()
    drive = Drive()
    loop = asyncio.get_running_loop()
    closing = asyncio.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(sig, closing.set)
    try:
        # wlan0 may be in station mode during service restart. Bind ONLY the AP
        # address, without changing global sysctls or exposing the home network.
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if not SIM:
            sock.setsockopt(socket.IPPROTO_IP, getattr(socket, "IP_FREEBIND", 15), 1)
        sock.bind((HOST, PORT))
        sock.setblocking(False)
        async with serve(client, sock=sock, process_request=page, origins=["http://" + AUTHORITY],
                         max_size=512, max_queue=4, compression=None, close_timeout=.4,
                         ping_interval=3, ping_timeout=3, open_timeout=4):
            while not closing.is_set():
                drive.tick()
                rclpy.spin_once(drive, timeout_sec=0)
                await asyncio.sleep(.005)
            if drive.owner is not None or drive.phase == "following":
                drive.stop("服务退出")
    finally:
        if drive.owner is not None or drive.phase == "following":
            drive.stop("服务退出")
        drive.vision.stop()
        while drive.vision.proc:
            drive.vision.poll(clock())
            await asyncio.sleep(.05)
        drive.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    asyncio.run(main())
