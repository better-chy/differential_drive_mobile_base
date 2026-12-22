#!/usr/bin/env bash
# 一键运行 micro_motion.py（原地小范围动作测试：前进/后退 2 cm、左右各转 10°）
#
# 自动处理两件 micro_motion.py 会自检失败的事：
#   1. ROS 域对齐到 67（chassis_driver 跑在域 67 + ROS_LOCALHOST_ONLY=1）
#   2. 临时停掉 chassis-web.service（它在 /cmd_vel 上占一个发布者名额，
#      micro_motion.py 发现 >1 个发布者会直接报错退出）
#
# 用法：
#   bash ~/Desktop/run_micro_motion.sh            # 跑一轮
#   bash ~/Desktop/run_micro_motion.sh --repeat   # 循环直到 Ctrl+C

# 注意：不能用 `set -u` 包裹 source。ROS 的 setup.bash 会引用未定义变量
# （如 AMENT_TRACE_SETUP_FILES），在 -u 下会直接 "unbound variable" 并让脚本退出。
set -u

export ROS_DOMAIN_ID=67
export ROS_LOCALHOST_ONLY=1
set +u
# shellcheck disable=SC1091
source /opt/ros/foxy/setup.bash
# shellcheck disable=SC1091
source "$HOME/chassis_ws/install/setup.bash"
set -u

SCRIPT="$HOME/Desktop/micro_motion.py"
WEB_WAS_ACTIVE=0

cleanup() {
  if [ "$WEB_WAS_ACTIVE" = "1" ]; then
    echo ""
    echo "[恢复] 重新启动 chassis-web.service"
    sudo -n systemctl start chassis-web.service 2>/dev/null || \
      echo "[警告] 自动恢复失败，请手动执行: sudo systemctl start chassis-web.service"
  fi
}
trap cleanup EXIT INT TERM

if [ ! -f "$SCRIPT" ]; then
  echo "[错误] 找不到 $SCRIPT"
  exit 1
fi

# ---- 1. 腾出 /cmd_vel 的发布者名额 ----
if systemctl is-active --quiet chassis-web.service; then
  WEB_WAS_ACTIVE=1
  echo "[准备] 停掉 chassis-web.service（它占用 /cmd_vel 发布者名额）"
  sudo -n systemctl stop chassis-web.service
  sleep 3
fi

# ---- 2. 底盘驱动必须在跑 ----
if ! systemctl is-active --quiet chassis-can.service; then
  echo "[错误] chassis-can.service 未运行，底盘驱动没起来。"
  echo "       请先执行: sudo systemctl start chassis-can.service"
  exit 1
fi

# ---- 3. 域内可见性自检 ----
echo "[检查] ROS_DOMAIN_ID=$ROS_DOMAIN_ID ROS_LOCALHOST_ONLY=$ROS_LOCALHOST_ONLY"
if ! timeout 8 ros2 node list 2>/dev/null | grep -q chassis_driver; then
  echo "[错误] 域 $ROS_DOMAIN_ID 下看不到 /chassis_driver 节点。"
  exit 1
fi
if ! timeout 8 ros2 service list 2>/dev/null | grep -q 'chassis/enable'; then
  echo "[错误] 看不到 /chassis/enable 服务。"
  exit 1
fi
echo "[检查] 底盘驱动与服务就绪"

echo ""
echo "⚠️  车会前进 2 cm / 后退 2 cm / 左转 10° / 右转 10°，请留出 30 cm 空间"
echo ""
sleep 2

python3 "$SCRIPT" "$@"
exit $?
