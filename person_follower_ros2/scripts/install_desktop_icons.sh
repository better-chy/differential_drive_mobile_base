#!/usr/bin/env bash
# 部署/修复桌面图标：
#   1. 把 follow_test.sh 与三个 .desktop 图标同步到 ~/Desktop
#   2. 修正 CRLF 换行与可执行权限
#   3. 关键：给 .desktop 打上 metadata::trusted 标记
#      —— GNOME/Nautilus 桌面对"不受信任"的 .desktop 双击会用文本编辑器打开，
#         而不是执行它。系统自带的 nv_*.desktop 都带 trusted 标记。
#
# 用法（在本机 SSH 上执行）：
#   bash install_desktop_icons.sh
set -euo pipefail

SRC_DIR="${1:-$(cd "$(dirname "$0")" && pwd)}"
DESKTOP_DIR="$HOME/Desktop"

mkdir -p "$DESKTOP_DIR"

echo "[1/3] 复制文件到 $DESKTOP_DIR"
cp -f "$SRC_DIR/follow_test.sh" "$DESKTOP_DIR/follow_test.sh"
# 源文件既可能是仓库里的英文名，也可能是桌面上已改名的中文名，两种都认
copy_icon() {
  local target="$1"; shift
  for cand in "$@"; do
    if [ -f "$SRC_DIR/$cand" ]; then
      cp -f "$SRC_DIR/$cand" "$DESKTOP_DIR/$target"
      echo "      $cand -> $target"
      return 0
    fi
  done
  echo "      跳过 $target（源目录里没找到对应 .desktop）"
  return 0
}
copy_icon "一键测试.desktop"     follow_test_test.desktop    一键测试.desktop
copy_icon "一键实机验证.desktop" follow_test_real.desktop    一键实机验证.desktop
copy_icon "只监控和画面.desktop" follow_test_monitor.desktop 只监控和画面.desktop

echo "[2/3] 修正换行与权限"
for f in "$DESKTOP_DIR/follow_test.sh" "$DESKTOP_DIR"/*.desktop; do
  [ -f "$f" ] || continue
  sed -i 's/\r$//' "$f"
  chmod +x "$f"
done
bash -n "$DESKTOP_DIR/follow_test.sh" && echo "      follow_test.sh 语法 OK"

echo "[3/3] 标记 .desktop 为 trusted"
# gio 写入 gvfs 元数据；必须在图形会话的 DBus 下执行才会被桌面识别
export DBUS_SESSION_BUS_ADDRESS="${DBUS_SESSION_BUS_ADDRESS:-unix:path=/run/user/$(id -u)/bus}"
export DISPLAY="${DISPLAY:-:0}"

for f in "$DESKTOP_DIR"/*.desktop; do
  [ -f "$f" ] || continue
  base="$(basename "$f")"
  if gio set "$f" metadata::trusted true 2>/dev/null; then
    if gio info -a metadata::trusted "$f" 2>/dev/null | grep -q 'metadata::trusted: true'; then
      echo "      OK   $base"
    else
      echo "      警告 $base 标记未生效（需在图形会话内执行本脚本）"
    fi
  else
    echo "      失败 $base（gio set 报错）"
  fi
done

echo ""
echo "完成。现在可以双击桌面图标："
echo "  一键测试 / 一键实机验证 / 只监控和画面"
echo ""
echo "如果双击仍然打开文本编辑器，请手动："
echo "  右键图标 → 属性 → 勾选「允许作为程序执行文件」，或右键 →「允许启动」"
