#!/usr/bin/env bash
# Install OrbbecSDK_ROS2 (v2-main) for Orbbec Gemini 305 on Jetson AGX Xavier
# Target: Ubuntu 20.04 / ROS 2 Foxy / aarch64
set -euo pipefail

WS_DIR="${1:-$HOME/chassis_ws}"
SRC_DIR="$WS_DIR/src"
REPO_DIR="$SRC_DIR/OrbbecSDK_ROS2"

echo "=== [1/5] Installing ROS 2 Foxy & Orbbec system dependencies ==="
# 无外网时 apt-get update 会失败并因 set -e 中断整个脚本，因此允许其失败。
# 若依赖已用离线 deb 装好，可跳过网络直接继续。
sudo apt-get update || echo "WARN: apt-get update failed (offline?); continuing with already-installed packages"
sudo apt-get install -y \
  git \
  libgflags-dev \
  nlohmann-json3-dev \
  libgoogle-glog-dev \
  libusb-1.0-0-dev \
  libeigen3-dev \
  ros-foxy-image-transport \
  ros-foxy-image-publisher \
  ros-foxy-camera-info-manager \
  ros-foxy-diagnostic-updater \
  ros-foxy-diagnostic-msgs \
  ros-foxy-statistics-msgs \
  ros-foxy-backward-ros \
  python3-colcon-common-extensions \
  || echo "WARN: some packages could not be installed; verify with dpkg -s <pkg>"

echo "=== [2/5] Obtaining OrbbecSDK_ROS2 (branch: v2-main) ==="
mkdir -p "$SRC_DIR"
if [ -d "$REPO_DIR" ] && [ -f "$REPO_DIR/orbbec_camera/CMakeLists.txt" ]; then
  echo "Repository already present at $REPO_DIR; skipping download."
elif [ -n "${ORBBEC_SRC_TARBALL:-}" ] && [ -f "$ORBBEC_SRC_TARBALL" ]; then
  # 离线场景：从预先下载好的 tarball 解压（v2-main 的 arm64 预编译 SDK 已内含，无需子模块）
  echo "Extracting pre-fetched tarball: $ORBBEC_SRC_TARBALL"
  tmp_extract="$(mktemp -d)"
  tar -xzf "$ORBBEC_SRC_TARBALL" -C "$tmp_extract"
  src_root="$(find "$tmp_extract" -maxdepth 2 -name orbbec_camera -type d | head -1)"
  src_root="$(dirname "$src_root")"
  rm -rf "$REPO_DIR"
  cp -a "$src_root" "$REPO_DIR"
  rm -rf "$tmp_extract"
  echo "Extracted to $REPO_DIR"
else
  git clone -b v2-main https://github.com/orbbec/OrbbecSDK_ROS2.git "$REPO_DIR" \
    || { echo "ERROR: git clone failed (offline?). Pre-fetch the repo on a networked PC," \
               "copy it to the Jetson, then re-run with ORBBEC_SRC_TARBALL=/path/to/orbbec_arm64.tar.gz"; \
         exit 1; }
fi

echo "=== [3/5] Installing Orbbec USB udev rules ==="
if [ -f "$REPO_DIR/orbbec_camera/scripts/install_udev_rules.sh" ]; then
  sudo bash "$REPO_DIR/orbbec_camera/scripts/install_udev_rules.sh"
elif [ -f "$REPO_DIR/orbbec_camera/scripts/install.sh" ]; then
  sudo bash "$REPO_DIR/orbbec_camera/scripts/install.sh"
elif [ -f "$REPO_DIR/scripts/install_udev_rules.sh" ]; then
  sudo bash "$REPO_DIR/scripts/install_udev_rules.sh"
else
  echo "WARN: udev install script not found automatically; check $REPO_DIR for 99-obsensor-libusb.rules"
fi
sudo udevadm control --reload-rules
sudo udevadm trigger

echo "=== [4/5] Building orbbec_camera packages in $WS_DIR ==="
set +u
source /opt/ros/foxy/setup.bash
set -u
cd "$WS_DIR"
colcon build \
  --packages-up-to orbbec_camera \
  --event-handlers console_direct+ \
  --cmake-args -DCMAKE_BUILD_TYPE=Release

echo "=== [5/5] Done ==="
echo "Re-plug your Orbbec Gemini 305 into a USB 3.0 port, then verify with:"
echo "  source $WS_DIR/install/setup.bash"
echo "  ros2 launch orbbec_camera gemini_301_series.launch.py depth_registration:=true color_width:=848 color_height:=480 depth_width:=848 depth_height:=480"
