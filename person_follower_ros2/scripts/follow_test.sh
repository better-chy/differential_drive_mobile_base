#!/usr/bin/env bash
# =============================================================================
#  person_follower 一键测试 / 实机验证
# -----------------------------------------------------------------------------
#  用法:
#     ./follow_test.sh            # 交互选择模式
#     ./follow_test.sh test       # 测试模式：不启动底盘，/cmd_vel 不会驱动实车
#     ./follow_test.sh real       # 实机验证：启动 chassis_driver，小车会真的动！
#     ./follow_test.sh monitor    # 只监控：节点已在运行时，仅打印状态 + 打开 rviz2
#
#  功能:
#     1) 启动 bringup_all.launch.py（相机 + person_follower_node）
#     2) 打开 rviz2 并自动加载预置配置（显示 /person_follower/debug_image）
#     3) 当前终端每秒打印一行关键状态字段
#     4) Ctrl+C 一键退出并清理所有子进程
# =============================================================================

set -o pipefail

MODE="${1:-}"
if [ -z "$MODE" ]; then
  echo "=============================================="
  echo "  person_follower 一键测试 / 实机验证"
  echo "=============================================="
  echo "  1) test    测试模式（不启动底盘，小车不会动）"
  echo "  2) real    实机验证（启动 chassis_driver，小车会动！）"
  echo "  3) monitor 只监控（节点已在运行，仅看状态 + rviz2）"
  read -r -p "请输入 1/2/3 [默认 1]: " _ans
  case "${_ans:-1}" in
    1) MODE=test ;;
    2) MODE=real ;;
    3) MODE=monitor ;;
    *) echo "无效输入: $_ans"; exit 1 ;;
  esac
fi

case "$MODE" in
  test|real|monitor) ;;
  *) echo "未知模式: $MODE（可选 test / real / monitor）"; exit 1 ;;
esac

# ------------------------------ 环境 ------------------------------
ROS_SETUP="/opt/ros/foxy/setup.bash"
WS_DIR="${FOLLOWER_WS:-$HOME/chassis_ws}"

if [ ! -f "$ROS_SETUP" ]; then
  echo "[错误] 找不到 $ROS_SETUP"; exit 1
fi
# shellcheck disable=SC1090
source "$ROS_SETUP"

if [ -f "$WS_DIR/install/setup.bash" ]; then
  # shellcheck disable=SC1090
  source "$WS_DIR/install/setup.bash"
else
  echo "[警告] 找不到 $WS_DIR/install/setup.bash，person_follower 可能不可用"
fi

# 从 SSH 运行时没有 DISPLAY，rviz2 需要图形会话（:0）
export DISPLAY="${DISPLAY:-:0}"

# ------------------------------ ROS 域必须与常驻底盘驱动一致 ------------------------------
# chassis-can.service 里的 chassis_node 用 ROS_DOMAIN_ID=67 + ROS_LOCALHOST_ONLY=1
# （见 ~/jetson_chassis_web/README.md：「运行 ROS 域为 67，仅本机通信。
#   不要再启动第二个串口驱动。」）
# 一键脚本若用默认域 0，两边在不同 DDS 域里互相看不见：
# /cmd_vel 订阅数为 0、/chassis/status 无发布者 → 识别正常但车完全不动。
# 因此这里自动探测常驻底盘的域并对齐；没有常驻底盘时才用默认 0。
detect_chassis_env() {
  local pid
  pid="$(pgrep -f 'chassis_driver/lib/chassis_driver/chassis_node' | head -1)"
  [ -n "$pid" ] || return 1
  [ -r "/proc/$pid/environ" ] || return 1
  tr '\0' '\n' < "/proc/$pid/environ" 2>/dev/null
}

if CHASSIS_ENV="$(detect_chassis_env)" && [ -n "$CHASSIS_ENV" ]; then
  DETECTED_DOMAIN="$(printf '%s\n' "$CHASSIS_ENV" | sed -n 's/^ROS_DOMAIN_ID=//p' | head -1)"
  DETECTED_LOCALHOST="$(printf '%s\n' "$CHASSIS_ENV" | sed -n 's/^ROS_LOCALHOST_ONLY=//p' | head -1)"
  export ROS_DOMAIN_ID="${DETECTED_DOMAIN:-0}"
  export ROS_LOCALHOST_ONLY="${DETECTED_LOCALHOST:-0}"
  echo "[环境] 检测到常驻 chassis_node (pid $(pgrep -f 'chassis_driver/lib/chassis_driver/chassis_node' | head -1))"
  echo "       已对齐 ROS_DOMAIN_ID=$ROS_DOMAIN_ID ROS_LOCALHOST_ONLY=$ROS_LOCALHOST_ONLY"
else
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
  export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
  echo "[环境] 未检测到常驻 chassis_node，使用 ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
fi

CFG_DIR="$HOME/.config/person_follower"
LOG_DIR="$HOME/follow_test_logs"
mkdir -p "$CFG_DIR" "$LOG_DIR"
STAMP="$(date +%Y%m%d_%H%M%S)"

PIDS=()
cleanup() {
  trap - INT TERM HUP EXIT
  echo ""
  echo "[退出] 正在停止本次启动的进程 ..."
  # 子进程都用 setsid 启动，各自是独立进程组长，kill 负号可连同相机/底盘节点一起收掉
  for p in "${PIDS[@]}"; do
    kill -INT -- "-$p" 2>/dev/null || kill -INT "$p" 2>/dev/null
  done
  for _ in 1 2 3 4 5; do
    local_alive=0
    for p in "${PIDS[@]}"; do
      if kill -0 "$p" 2>/dev/null; then local_alive=1; fi
    done
    [ "$local_alive" = "0" ] && break
    sleep 1
  done
  for p in "${PIDS[@]}"; do
    kill -TERM -- "-$p" 2>/dev/null || kill -TERM "$p" 2>/dev/null
  done
  sleep 1
  for p in "${PIDS[@]}"; do
    kill -9 -- "-$p" 2>/dev/null || kill -9 "$p" 2>/dev/null
  done
  echo "[退出] 已清理。日志目录: $LOG_DIR"
}
trap cleanup INT TERM HUP EXIT

have_topic() {
  timeout 8 ros2 topic list 2>/dev/null | grep -qx "$1"
}

# ------------------------------ rviz2 预置配置 ------------------------------
RVIZ_CFG="$CFG_DIR/follower_test.rviz"
cat > "$RVIZ_CFG" <<'RVIZ_EOF'
Panels:
  - Class: rviz_common/Displays
    Name: Displays
  - Class: rviz_common/Views
    Name: Views
Visualization Manager:
  Class: ""
  Displays:
    - Alpha: 1
      Class: rviz_default_plugins/Image
      Enabled: true
      Max Value: 1
      Median window: 5
      Min Value: 0
      Name: FollowerDebug
      Normalize Range: true
      Queue Size: 5
      Topic:
        Depth: 5
        Durability Policy: Volatile
        Filter size: 10
        History Policy: Keep Last
        Reliability Policy: Best Effort
        Value: /person_follower/debug_image
      Transport Hint: raw
      Unreliable: false
      Value: true
  Enabled: true
  Global Options:
    Background Color: 48; 48; 48
    Fixed Frame: camera_color_optical_frame
    Frame Rate: 30
  Name: root
  Tools:
    - Class: rviz_default_plugins/Interact
      Hide Inactive Objects: true
    - Class: rviz_default_plugins/MoveCamera
    - Class: rviz_default_plugins/Select
  Value: true
  Views:
    Current:
      Class: rviz_default_plugins/Orbit
      Name: Current View
      Target Frame: <Fixed Frame>
      Value: Orbit (rviz_default_plugins)
    Saved: ~
Window Geometry:
  Displays:
    collapsed: true
  Views:
    collapsed: true
  FollowerDebug:
    collapsed: false
  Height: 1000
  Width: 1600
RVIZ_EOF

# ------------------------------ 状态监控（每秒一行） ------------------------------
MON_PY="$CFG_DIR/status_monitor.py"
cat > "$MON_PY" <<'PY_EOF'
#!/usr/bin/env python3
"""订阅 /person_follower/status，每秒打印一行关键字段。"""
import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

TOPIC = '/person_follower/status'
C_RESET = '\033[0m'
C_GREEN = '\033[32m'
C_YELLOW = '\033[33m'
C_RED = '\033[31m'
C_DIM = '\033[2m'


def fmt_num(val, spec='%+.2f', none='  -- '):
    if val is None:
        return none
    try:
        return spec % float(val)
    except Exception:
        return none


class StatusMonitor(Node):
    def __init__(self):
        super().__init__('person_follower_status_monitor')
        self.latest = None
        self.rx_total = 0
        self.rx_window = 0
        self.last_rx = 0.0
        self.create_subscription(String, TOPIC, self.on_msg, 10)
        self.create_timer(1.0, self.on_tick)
        print('=' * 118)
        print('时间      状态           ID   距离(m)/来源      方位(deg)   v(m/s)   w(rad/s)  障碍  图像  FPS   底盘     原因')
        print('=' * 118, flush=True)

    def on_msg(self, msg):
        try:
            self.latest = json.loads(msg.data)
        except Exception:
            self.latest = None
            return
        self.rx_total += 1
        self.rx_window += 1
        self.last_rx = time.time()

    def on_tick(self):
        ts = time.strftime('%H:%M:%S')
        rate = self.rx_window
        self.rx_window = 0
        d = self.latest
        if d is None:
            print('[%s] %s等待 %s ... 已收到 %d 条%s' % (ts, C_YELLOW, TOPIC, self.rx_total, C_RESET), flush=True)
            return

        stale = (time.time() - self.last_rx) > 3.0
        state = str(d.get('state', '?'))
        if state == 'LOCKED':
            scol = C_GREEN
        elif state in ('SEARCHING', 'LOST_COASTING', 'REACQUIRE'):
            scol = C_YELLOW
        else:
            scol = C_DIM

        tid = d.get('track_id')
        tid_s = ('#%s' % tid) if tid is not None else '--'
        dist = fmt_num(d.get('distance_m'), '%.2f', ' -- ')
        src = str(d.get('distance_source', 'none'))
        bearing = fmt_num(d.get('bearing_deg'), '%+6.1f', '   -- ')
        v = fmt_num(d.get('linear_x'), '%+.2f')
        w = fmt_num(d.get('angular_z'), '%+.2f')
        obst = 'YES' if d.get('obstacle_too_close') else ' no'
        img = 'OK' if d.get('image_fresh') else 'STALE'
        fps = fmt_num(d.get('vision_fps'), '%.1f', ' -- ')
        armed = d.get('chassis_armed')
        armed_s = {True: 'armed', False: 'off', None: '  -- '}[armed]
        reason = str(d.get('reason', ''))[:38]

        line = '[%s] %s%-14s%s %-4s %6s/%-6s %9s  %s  %s  %-5s %-5s %5s  %-7s %s' % (
            ts, scol, state, C_RESET, tid_s, dist, src, bearing, v, w,
            obst, img, fps, armed_s, reason)
        if d.get('obstacle_too_close'):
            line = C_RED + line + C_RESET
        if stale:
            line += '   %s[数据停滞 %.0fs]%s' % (C_RED, time.time() - self.last_rx, C_RESET)
        line += '  %s%dx/s%s' % (C_DIM, rate, C_RESET)
        print(line, flush=True)


def main():
    rclpy.init()
    node = StatusMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
PY_EOF

# ------------------------------ 启动节点 ------------------------------
# 注意：不能只靠 ros2 topic list 判断节点是否在跑——进程刚退出时 DDS 发现缓存
# 仍会让话题短暂可见，会误判成"已在运行"。这里以进程为准。
node_running() {
  pgrep -f 'person_follower_node' >/dev/null 2>&1
}

if [ "$MODE" != "monitor" ]; then
  if node_running; then
    echo "[提示] 检测到 person_follower_node 进程已在运行，跳过启动（按 monitor 模式运行）。"
    echo "       如需重启节点，请先关闭已有的 bringup 终端。"
    MODE="monitor"
  fi
fi

if [ "$MODE" != "monitor" ]; then
  if [ "$MODE" = "real" ]; then
    echo "[模式] 实机验证：会启动 chassis_driver，小车会真的移动！"
    echo "       请确认小车周围 1.5 米内没有人和障碍物。"
    for s in 5 4 3 2 1; do
      echo -n "  $s ... "
      sleep 1
    done
    echo ""

    # udev 规则里带 SYSTEMD_WANTS+=chassis-can.service，CAN 适配器一插上系统就会
    # 常驻一个 chassis_node。此时若再用 use_chassis:=true 启一个，两个节点会抢
    # 同一个 /dev/chassis_can，后启动的直接 FATAL 退出。
    if pgrep -f 'chassis_driver/lib/chassis_driver/chassis_node' >/dev/null 2>&1; then
      echo "[检测] 已有 chassis_node 常驻（chassis-can.service），复用它，"
      echo "       本次不再启动底盘节点。"
      USE_CHASSIS=false
      CHASSIS_REUSED=1
    else
      USE_CHASSIS=true
      CHASSIS_REUSED=0
    fi
  else
    USE_CHASSIS=false
    CHASSIS_REUSED=0
    echo "[模式] 测试模式：不启动底盘，/cmd_vel 不会驱动实车"
  fi

  BRINGUP_LOG="$LOG_DIR/bringup_$STAMP.log"
  echo "[启动] ros2 launch person_follower bringup_all.launch.py use_chassis:=$USE_CHASSIS"
  echo "[日志] $BRINGUP_LOG"
  setsid ros2 launch person_follower bringup_all.launch.py use_chassis:="$USE_CHASSIS" \
    > "$BRINGUP_LOG" 2>&1 &
  PIDS+=($!)

  echo -n "[等待] person_follower 节点上线 "
  READY=0
  for i in $(seq 1 60); do
    if node_running && have_topic "/person_follower/status"; then
      echo " 就绪(${i}s)"
      READY=1
      break
    fi
    echo -n "."
    sleep 1
  done
  if [ "$READY" != "1" ]; then
    echo ""
    echo "[错误] 60 秒内未检测到 person_follower 节点，日志末尾："
    tail -n 30 "$BRINGUP_LOG"
    exit 1
  fi

  # 复用常驻底盘时，必须确认它真的活着并且串口打开了，否则车还是不会动。
  if [ "${CHASSIS_REUSED:-0}" = "1" ]; then
    echo -n "[检查] 常驻 chassis_node 串口状态 "
    for i in $(seq 1 10); do
      if timeout 5 ros2 topic info /cmd_vel 2>/dev/null | grep -qE 'Subscription count: [1-9]'; then
        echo " 已订阅 /cmd_vel"
        break
      fi
      if [ "$i" = "10" ]; then
        echo ""
        echo "[错误] 常驻 chassis_node 没有订阅 /cmd_vel，车不会动。"
        echo "       查看日志： sudo journalctl -u chassis-can.service -n 30"
        echo "       或改用 test 模式排查。"
        exit 1
      fi
      echo -n "."
      sleep 1
    done
  fi
fi

# ------------------------------ 启动 rviz2 ------------------------------
RVIZ_LOG="$LOG_DIR/rviz_$STAMP.log"
if [ "${FOLLOW_NO_RVIZ:-0}" = "1" ]; then
  echo "[跳过] FOLLOW_NO_RVIZ=1，本次不启动 rviz2"
else
  echo "[启动] rviz2 -d $RVIZ_CFG"
  setsid rviz2 -d "$RVIZ_CFG" > "$RVIZ_LOG" 2>&1 &
  PIDS+=($!)
  sleep 4
  if ! kill -0 "${PIDS[-1]}" 2>/dev/null; then
    echo "[警告] rviz2 似乎启动失败，日志末尾："
    tail -n 20 "$RVIZ_LOG"
  fi

  # 可选：同时开 rqt_image_view 看大图  FOLLOW_WITH_RQT=1
  if [ "${FOLLOW_WITH_RQT:-0}" = "1" ]; then
    echo "[启动] rqt_image_view /person_follower/debug_image"
    setsid rqt_image_view /person_follower/debug_image \
      > "$LOG_DIR/rqt_$STAMP.log" 2>&1 &
    PIDS+=($!)
  fi
fi

echo ""
echo "提示：画面在 rviz2 左侧的 FollowerDebug 面板里（可拖动放大）。"
echo "      需要更大画面可另开终端运行： rqt_image_view /person_follower/debug_image"
echo "      按 Ctrl+C 结束并清理所有进程。"
echo ""

# ------------------------------ 监控（前台） ------------------------------
python3 "$MON_PY" &
MON_PID=$!
PIDS+=("$MON_PID")
wait "$MON_PID"
