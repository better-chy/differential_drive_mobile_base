> 整体总览请先看 [仓库总 README](../README.md)，手机热点网页入口见 [jetson_chassis_web/README.md](../jetson_chassis_web/README.md)，当前生效限速以 [LIMITS.md](../jetson_chassis_web/LIMITS.md) 为准。本文保留桌面原工程及历史调试记录。

# 项目交接说明（给接手的 Agent / 开发者）

> 生成时间：2026-12-22
> 目标：让接手者在不重新踩坑的前提下继续开发本工程。

---

## 1. 这是什么项目

`person_follower_ros2` —— 基于 ROS 2 Foxy 的人体跟随小车。

- **感知**：Orbbec Gemini 305 深度相机 + YOLO11n（TensorRT FP16）检测人
- **决策**：锁定跟踪 + 深度/外观融合测距 + PD 运动控制
- **执行**：通过 `/cmd_vel` 驱动底盘（`chassis_driver` → USB-CAN-A → STM32 → 电机）

硬件平台：Jetson AGX Xavier（Ubuntu 20.04 / JetPack 5.1.8 / CUDA 11.4 / TensorRT 8.5.2）。

---

## 2. 目录结构

```
person_follower_ros2/
├── README.md                    # 部署全流程（Windows 导 ONNX → Jetson 编引擎 → 装驱动 → 编译 → 实机验证）
├── docs/
│   ├── DESIGN.md                # 架构、测距融合、锁人状态机
│   └── TUNING.md                # 调参速查手册（8 组参数逐项说明 + 症状速查表）
├── person_follower/             # ROS 2 包本体
│   ├── config/follower.yaml     # ★ 所有参数唯一入口
│   ├── launch/                  # bringup_all.launch.py / follower.launch.py
│   ├── person_follower/         # detector / tracker / controller / distance_estimator
│   │                            # / appearance / visualizer / follower_node / types
│   └── test/                    # 4 个 pytest 文件，17 个用例
└── scripts/
    ├── export_yolo11_onnx.py    # Windows 侧：yolo11n.pt → yolo11n.onnx (opset 13)
    ├── build_trt_engine_jetson.sh   # Jetson 侧：trtexec 编 FP16 engine
    ├── install_orbbec_ros2_foxy.sh  # Jetson 侧：离线安装 OrbbecSDK_ROS2
    ├── follow_test.sh           # ★ 一键测试/实机验证（启动节点 + rviz2 + 每秒一行状态）
    ├── follow_test_*.desktop    # 三个桌面图标（测试 / 实机验证 / 只监控）
    ├── install_desktop_icons.sh # 安装图标（自动打 metadata::trusted 标记）
    └── run_micro_motion.sh      # ★ 底盘单独点动测试（自动对齐 ROS 域）
```

---

## 3. 当前状态：已跑通，可实机跟随

2026-12-22 用户实测「跟人没问题」。

已验证的指标：
- 视觉 FPS 26–32（开着 rviz2 的情况下）
- 相机彩色 28.9 fps / 深度 29.4 fps
- 底盘链路：ROS → chassis_driver → USB-CAN-A → STM32 → 电机 全通，轮速反馈正常（实测 9.3 RPM）
- 17 个 pytest 用例通过

---

## 4. ★★★ 最重要的一条：ROS 域

**底盘驱动跑在 `ROS_DOMAIN_ID=67` + `ROS_LOCALHOST_ONLY=1`（systemd 常驻），不是默认的 0。**

这是「识别正常但车不动」的历史根因。域不同的节点互相完全看不见——跟随节点在域 0 发 `/cmd_vel`，域 67 的底盘收不到。

项目约定见 `~/jetson_chassis_web/README.md`：「运行 ROS 域为 67，仅本机通信。不要再启动第二个串口驱动。」

**任何新建的脚本/节点都必须：**

```bash
export ROS_DOMAIN_ID=67 ROS_LOCALHOST_ONLY=1
```

`follow_test.sh` 和 `run_micro_motion.sh` 已内建自动探测与对齐，改脚本时别把这段删了。

### 域之外的第二道坎：`chassis-web.service`

`chassis-web.service`（网页/热点控制端）常驻在 `/cmd_vel` 上占一个发布者名额。
任何要独占 `/cmd_vel` 的脚本（例如 `micro_motion.py`）发现发布者 >1 会直接拒跑，必须先：

```bash
sudo systemctl stop chassis-web.service
```

---

## 5. 关键坑位清单（都已在代码里修好，改动时注意别回退）

### 5.1 debug 画面必须限帧 + 缩放

只要 rviz2/rqt 一订阅 `/person_follower/debug_image`，视觉 FPS 就从 29 掉到 3.3。
根因：每帧渲染 + 发布 848×480 BGR（1.2 MB）阻塞视觉线程，与订阅者快慢无关。

修复（`follower_node.py` + `follower.yaml`）：

```yaml
debug_image_max_fps: 5.0    # 只限帧不够！10 FPS 时仍掉到 12
debug_image_scale: 0.5      # 必须同时缩放减小单帧字节数
```

### 5.2 rviz2 的 QoS 必须是 Best Effort

`/person_follower/debug_image` 发布端用 `qos_profile_sensor_data`。
rviz2 Image display 若用默认 Reliable → **画面空白**。`follow_test.sh` 生成的 rviz 配置已设好。

### 5.3 `.desktop` 图标需要 `metadata::trusted`

GNOME 双击新放的 `.desktop` 会用文本编辑器打开。必须：

```bash
gio set ~/Desktop/xxx.desktop metadata::trusted true
```

重新上传 `.desktop` 会重置该标记 —— 所以用 `install_desktop_icons.sh` 统一安装。
`gio launch` 在该 GLib 版本不存在。

### 5.4 改参数必须重启节点

`follower_node.py` 所有参数在 `__init__` 里 `declare_parameter(...).value` 一次性读入缓存，
**没有注册 `on_set_parameters_callback`**。

所以 `ros2 param set /person_follower_node xxx` **无效**。正确流程：

```bash
nano ~/chassis_ws/src/person_follower/config/follower.yaml
cd ~/chassis_ws && colcon build --packages-select person_follower --symlink-install
# 重启一键脚本
```

临时试参可复制一份 yaml，用 `follower_params:=/home/jetson/my_test.yaml` 指过去。

### 5.5 udev 规则不要绑定 USB 物理端口

`/etc/udev/rules.d/99-chassis-web.rules` 原来写死 `KERNELS=="1-1.3"`，换拓展坞插口后
CAN 适配器变成 `1-2.2.1`，`/dev/chassis_can` 符号链接不生成 → `chassis_driver` 启动即 FATAL。

已改成只按芯片 VID/PID 匹配（`1a86:7523`，CH340/CH341）。原规则备份在 `99-chassis-web.rules.bak`。

### 5.6 Jetson 上 CUDA 11.4 / 12.2 混装

`detector.py` 的 `_CudaRuntime` 必须把 CUDA 11.4 绝对路径放在 `libcudart.so` 之前，
否则报 `cudaStreamCreate` runtime error 3。ldconfig 优先级用 `000_cuda-11-4.conf` 抢占。

---

## 6. 底盘 CAN 协议（`can_protocol.hpp`）

**ID 是小端**（`buffer[i+2] | buffer[i+3] << 8`），不是大端。

| ID | 方向 | 含义 |
|---|---|---|
| `0x310` | Jetson → STM32 | 命令帧：`opcode \| seq \| session(小端) \| 左轮(0.1RPM) \| 右轮(0.1RPM)` |
| `0x311` | STM32 → Jetson | **命令应答帧**：`state \| seq \| session \| 保留` |
| `0x312` | 周期 | 轮速（4×int16，左前/左后/右前/右后） |
| `0x313` | 周期 | 电流（同上） |
| `0x314/315/316` | 周期 | IMU 角度/陀螺/加速度（3×int16，`data[6]` 为读取状态） |
| `0x317` | 周期 | 磁力计 |

opcode：`0=Stop`、`1=Arm`、`2=Speed`。

### ⚠️ `0x311` 是应答帧，不是周期遥测

`stm32_online` 的判定只看 `0x311`：

```cpp
status.stm32_online = status_seen_ && secondsSince(last_status_) <= status_timeout_;
```

驱动不发 `0x310` 命令 → STM32 不回 `0x311` → `stm32_online` 变 `false`。

**所以「没人发 `/cmd_vel` 时 `stm32_online=false`」是完全正常的，不是故障。**
不要把它当成 CAN 不通的证据（曾因此误判为「USB-CAN 接错到 CAN1」）。

排查 CAN 时：周期存在的只有 `0x312`~`0x316`；要验证链路，主动发一条 `0x310`
看是否回 `0x311` 即可。

---

## 7. Jetson 环境速查

| 项 | 值 |
|---|---|
| 主机名 | 按目标机配置 |
| 工作空间 | `~/chassis_ws`（`person_follower` + `chassis_driver` + `chassis_interfaces`） |
| 源码 | `~/chassis_ws/src/person_follower`（`--symlink-install`） |
| 模型 | `~/models/yolo11n_fp16.engine`（6.98 MB） |
| 一键脚本 | `~/Desktop/follow_test.sh` + 三个 `.desktop` 图标 |
| 日志 | `~/follow_test_logs/` |
| systemd | `chassis-can.service`（底盘驱动）、`chassis-web.service`（网页控制端） |
| CAN 设备 | `/dev/chassis_can` → `ttyCH341USB0`（Waveshare USB-CAN-A，500 kbit/s） |



---

## 8. 一键脚本用法

```bash
~/Desktop/follow_test.sh test      # 不启底盘，车不会动
~/Desktop/follow_test.sh real      # 启 chassis_driver，车会真的动（5 秒倒计时）
~/Desktop/follow_test.sh monitor   # 节点已在跑时，只开 rviz2 + 打印状态
~/Desktop/run_micro_motion.sh      # 底盘单独点动：前进/后退 2cm、左右各转 10°
```

`follow_test.sh` 跑起来后终端**每秒一行关键字段**：

```
[12:00:01] LOCKED  #1  0.44/depth  +27.1  +0.00  +0.32  YES  OK  32.1  --  front obstacle stop  4x/s
```

依次为：时间、状态、锁定 ID、距离/来源、方位角、v、w、障碍、图像新鲜度、视觉 FPS、底盘、控制原因。

**`reason` 列是调参时最有用的字段**——直接告诉你控制器为什么不动
（`within stop distance` / `front obstacle stop` / `holding target distance` / `image stale`）。

---

## 9. 已知遗留 / 可继续做的事

1. **STM32 固件限速（历史记录）**：早期 CAN2 命令限 10 RPM ≈ 0.086 m/s，现最新版固件与 `chassis_driver` 已升级至 174 RPM 并支持使能协商（详见 [LIMITS.md](../jetson_chassis_web/LIMITS.md)）。固件源码位于本仓库根目录 `STM32_Code/User/MOTOR_ZLAC8015D/ZLAC8015D_Console.c`。
2. **`visualizer.py` 潜在防御性 bug**：`track is None` 时可能异常，运行时暂未触发，未修改。
3. **`usb_can_a_echo.py`**：发自定义帧 `321#1122` 等 `322#1122` 回声，**TIMEOUT 不能证明链路坏**
   （需要固件专门写回声逻辑）。判断链路请用主动发 `0x310` 的办法。
4. **调速三层闸门**：最终车速 = `max_linear_speed`(YAML) / PD+斜率限幅 / `chassis_driver` 限幅 /
   STM32 固件限速 四者中最严的那个。详见 `docs/TUNING.md`。

---

## 10. 排查方法备忘

- 判断「节点是否在跑」用 `pgrep -f person_follower_node`，**不要用 `ros2 topic list`**——
  进程刚退出时 DDS 发现缓存仍让话题可见，会误判。
- 后台启动（nohup/setsid &）的 shell 会忽略 SIGINT，trap 不触发；验证清理逻辑要用 SIGTERM。
- 远程 `pkill -f '<pattern>'` 会匹配到承载命令的 shell 自身，导致 SSH 被杀。应先 `ps` 取 PID 再 `kill`。
- `ros2 topic echo --once` 在 Foxy 不支持；看完整 JSON 要加 `--full-length`。
- `rqt_image_view` 需用 `ros2 run rqt_image_view rqt_image_view`（不在 PATH）。
- `gio launch` 在该 GLib 版本不存在，验证 `.desktop` 的 `Exec` 行请直接跑该命令。
- 抓 CAN 包**必须先读驱动的解析代码确认字节序**，别凭直觉。
