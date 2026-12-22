# ROS 2 底盘 SDK 接口规范（API_SPEC）

版本：0.4.0　|　适用环境：Jetson AGX Xavier · Ubuntu 20.04 · ROS 2 Foxy · aarch64

本文档是底盘驱动层交付给建图/导航（SLAM + Nav2）层的接口契约。
调用方只需要关心本文档描述的 ROS 2 话题、服务、参数和坐标系，
不需要了解 STM32、CAN、电机驱动器等底层细节。

---

## 1. 概述

- 底盘为**四轮差速**（四个轮毂电机，无转向机构），由 STM32F407 实时控制，
  Jetson 通过 **Waveshare USB-CAN-A（CH341 串口，500 kbit/s）** 与 STM32 的 CAN2 通信。
- 本 SDK 由三个包组成：`chassis_interfaces`（消息）、`chassis_description`（URDF）、
  `chassis_driver`（C++ 驱动节点）。
- 驱动节点默认**不使能**。必须先调用 `/chassis/enable` 才能控制底盘运动。

### 1.1 能力现状与验证状态（务必先读）

验证状态含义：**已实机验证** = 2026-12-15 在 Jetson + STM32 实机上跑通；
**待验证** = 代码已实现、固件已改，但**尚未烧录和实机确认**；
**未验证** = 代码已实现但未在实机确认；**不可用** = 依赖尚未完成的固件功能。

| 能力 | 状态 | 说明 |
| --- | --- | --- |
| `/chassis/enable` 使能/失能 | **已实机验证** | 固件支持 `0x310`/`0x311`；注意首次调用可能超时，见 §5.3 |
| `/chassis/status` 状态 | **已实机验证** | 实测 20.005 Hz；链路与控制字段正确 |
| 链路异常时持续上报状态 | **待验证** | v0.4.0 修复，见附录 B.2 |
| `/odom` 轮式里程计 | **待验证** | 依赖固件 `0x312` 轮速帧，v0.4.0 已实现 |
| `/imu/data` 姿态 | **待验证** | 依赖固件 `0x314`–`0x316`，v0.4.0 已实现 |
| `/joint_states` | **待验证** | 与 `/odom` 同一发布分支 |
| `odom → base_footprint` TF | **待验证** | 跟随 `/odom` |
| `/cmd_vel` 下发控制 | **未验证** | 代码已实现，**尚未在实机确认车轮实际转动** |
| `/chassis/reset_odom` | 未验证 | 驱动侧实现，不依赖固件 |
| 轮速 / 电流字段 | **待验证** | 依赖固件 `0x312`/`0x313`，v0.4.0 已实现 |

> **v0.4.0 交付后需要做两件事**：
> 1. 用 Keil 编译并烧录固件（`ZLAC8015D_Console.c` 已改），**本机无 ARM 工具链，未做编译验证**；
> 2. 重新 `colcon build` 驱动包，再按 §10 逐项验收。
>
> 在固件烧录前，`/odom`、`/imu/data`、`/joint_states` 仍然不会发布数据。

---

## 2. 硬件参数与坐标系

### 2.1 车体参数

| 项目 | 数值 | 备注 |
| --- | --- | --- |
| 车体外形 | 长 0.55 m × 宽 0.45 m × 高 0.16 m | Nav2 `footprint` 可直接使用 |
| 轮胎外径 | 0.165 m（半径 0.0825 m） | 驱动参数 `wheel_radius` |
| 物理轮距 | 0.45 m | 转向需使用**等效轮距**，见 §9 标定 |
| 轴距 | 约 0.40 m | 仅用于 URDF 摆放轮子 |
| 驱动方式 | 四轮差速 | 转弯时存在轮胎横向滑移 |
| 通信 | USB-CAN-A，500 kbit/s，标准帧 | 设备节点见 §3.1 |

### 2.2 坐标系（REP-103 / REP-105）

- **+X 指向车头，+Y 指向车体左侧，+Z 垂直向上**，右手系。
- **左转（逆时针）角速度为正**，`angular.z > 0` 表示左转。
- TF 树：

```text
odom ──(驱动节点，可关闭)──> base_footprint ──(固定)──> base_link
                                                            ├── imu_link   (JY901P)
                                                            ├── lidar_link (预留雷达安装点)
                                                            ├── wheel_fl / wheel_rl / wheel_fr / wheel_rr
```

- `base_footprint`：车体在地面上的投影中心。
- `base_link`：车体几何中心，默认高出地面 0.12 m。
- `imu_link`、`lidar_link` 的安装位姿需按实物修改 URDF 的 `imu_xyz` / `lidar_xyz` 参数。
- `/odom` 的 `child_frame_id` 为 `base_footprint`；`/imu/data` 的 `frame_id` 为 `imu_link`。

---

## 3. 部署与启动

### 3.1 串口设备

USB-CAN-A 插入后识别为 `/dev/ttyCH341USB0`（`lsusb` 显示 `1a86:7523`）。
该 VID/PID 与部分激光雷达、串口模块相同，**多设备同时接入时设备名会漂移**。

**推荐：安装 udev 规则固定设备名**

```bash
sudo cp ~/chassis_ws/src/chassis_driver/udev/99-chassis-can.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
sudo usermod -aG dialout "$USER"     # 重新登录后生效
ls -l /dev/chassis_can               # 确认指向 USB-CAN-A
```

> 若规则同时命中多个设备，用 `udevadm info -a -n /dev/ttyCH341USB0` 取物理口路径
> （`KERNELS`）或序列号（`ATTRS{serial}`）加进规则条件。

**未安装规则时**：`config/chassis.yaml` 默认写的是 `/dev/chassis_can`，
此时启动会因找不到设备直接退出。两种处理方式：

```bash
# 方式 A：改 yaml 里的 serial_port
# 方式 B：启动时覆盖参数（单终端调试用）
ros2 run chassis_driver chassis_node --ros-args -p serial_port:=/dev/ttyCH341USB0
```

### 3.2 编译与启动

```bash
cd ~/chassis_ws
colcon build --symlink-install
source install/setup.bash          # 每个新终端都要执行
ros2 launch chassis_driver chassis.launch.py
```

可选启动参数：

```bash
ros2 launch chassis_driver chassis.launch.py \
  params_file:=/path/to/chassis.yaml \
  use_robot_state_publisher:=true \
  use_sim_time:=false
```

启动后日志会提示 `Motion disabled.`，这是**预期的安全状态**。

> `chassis.launch.py` 会一并拉起 `robot_state_publisher`，依赖 `xacro`：
> `sudo apt install ros-foxy-xacro`。不需要 URDF 时可加 `use_robot_state_publisher:=false`。

---

## 4. Topic 接口

| 话题 | 类型 | 方向 | 频率 | QoS | frame_id |
| --- | --- | --- | --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 订阅 | 调用方决定，**≥ 4 Hz** | depth 1, best effort | — |
| `/chassis/status` | `chassis_interfaces/msg/ChassisStatus` | 发布 | 20 Hz（`control_period`） | depth 10, reliable | `base_footprint` |
| `/odom` | `nav_msgs/msg/Odometry` | 发布 | 20 Hz | depth 10, reliable | `odom` / `base_footprint` |
| `/imu/data` | `sensor_msgs/msg/Imu` | 发布 | 跟随固件，约 20 Hz | SensorData（best effort） | `imu_link` |
| `/joint_states` | `sensor_msgs/msg/JointState` | 发布 | 20 Hz | depth 10, reliable | — |
| `/tf` | `tf2_msgs/msg/TFMessage` | 发布 | 跟随 `/odom` | 默认 | `odom → base_footprint` |

> 发布者始终存在，`ros2 topic list` 能看到全部话题；但只有数据新鲜时才真正发布消息
> （见 §4.2、§4.3）。

### 4.1 `/cmd_vel`（订阅）

只使用 `linear.x`（m/s）与 `angular.z`（rad/s），其余字段忽略。

- 订阅 QoS 为 **best effort / depth 1**。调用方用 reliable 发布者也能匹配
  （提供的可靠性 ≥ 请求的），`ros2 topic pub` 默认即可。
- 超出 `max_linear_speed` / `max_angular_speed` 的值会被**限幅**（不报错）。
- 轮速超过 `max_rpm` 时**左右轮等比例缩放**，保持转弯曲率不变。
- 非有限值（NaN/Inf）会触发立即停车并解除使能。
- **必须持续发布**：超过 `cmd_vel_timeout`（默认 0.25 s）没有新消息，底盘自动停车并解除使能，
  需要重新调用 `/chassis/enable`。建议发布频率 10–20 Hz。
- **未使能时指令被静默丢弃**，不会报错，也不会改变状态。

### 4.2 `/odom`（发布）

- `pose`：由四轮实际转速积分得到的平面位姿 `(x, y, yaw)`，z/roll/pitch 恒为 0。
- `twist`：`linear.x` 与 `angular.z` 为当前实际速度。
- 协方差：仅 `x`、`y`、`yaw`、`vx`、`wz` 有值，其余轴填 `1e6` 表示不可用。
- 只有在轮速数据新鲜（`telemetry_timeout` 内）时才发布；数据缺失时**不发布假数据**。
- 积分用中点法（`mid_yaw = yaw + wz·dt/2`），`yaw` 归一化到 `[-π, π]`。
- 轮速帧约 10 Hz 到达，但 `/odom` 以 `control_period`（20 Hz）发布：
  两次遥测之间速度保持不变，位姿持续积分。

### 4.3 `/imu/data`（发布）

- 来源：STM32 侧 I²C1 上的 JY901P，经 CAN2 `0x314`–`0x316` 上传原始计数后换算。
- `orientation`：由 roll/pitch/yaw（ZYX）转四元数，航向使用模块自身参考系，
  **不是磁北**，需要上层用 `robot_localization` 融合。
- `angular_velocity`：单位 rad/s；`linear_acceleration`：单位 m/s²（含重力）。
- 三组数据（角度/角速度/加速度）**都新鲜且读取状态为成功**时才发布。

### 4.4 `/chassis/status`（发布）

`chassis_interfaces/msg/ChassisStatus` 字段：

| 字段 | 类型 | 含义 |
| --- | --- | --- |
| `control_source` | uint8 | 驱动节点当前控制状态，见 §7 |
| `stm32_state` | uint8 | STM32 回报的状态码，见 §7 |
| `armed` | bool | 是否已使能 |
| `stm32_online` | bool | `status_timeout` 内是否收到状态帧 |
| `odom_valid` | bool | 里程计数据是否新鲜 |
| `imu_online` | bool | IMU 数据是否新鲜 |
| `wheel_valid_mask` | uint8 | 位 0..3 = 左前/左后/右前/右后 轮速有效 |
| `wheel_speed_tenths_rpm` | int16[4] | 单位 0.1 RPM，前进为正 |
| `current_valid_mask` | uint8 | 同上，电流有效位 |
| `wheel_current_tenths_amp` | int16[4] | 单位 0.1 A |
| `detail` | string | 便于日志排查的文字说明，见下表 |

`detail` 取值（便于上层做日志与告警）：

| `detail` | 触发条件 |
| --- | --- |
| `motion disabled` | 启动后未使能 |
| `armed, waiting for /cmd_vel` | 已使能，尚未收到指令 |
| `following /cmd_vel` | 正在转发速度指令 |
| `/cmd_vel timeout` | 看门狗停车 |
| `STM32 status timeout` | 状态帧超时 |
| `STM32 is busy or has not confirmed the last stop` | STM32 忙 |
| `Wheel target rejected by STM32` | 目标超限被拒 |
| `STM32 could not confirm drive operation` | 驱动状态未确认 |
| `non-finite /cmd_vel` | 收到 NaN/Inf |

### 4.5 `/joint_states`（发布）

四个连续关节 `wheel_fl_joint`、`wheel_rl_joint`、`wheel_fr_joint`、`wheel_rr_joint`，
`position` 为积分角度（rad，正值向前滚动），`velocity` 为角速度（rad/s）。
仅用于可视化，可通过 `publish_joint_states` 关闭。

---

## 5. Service 接口

| 服务 | 类型 | 说明 |
| --- | --- | --- |
| `/chassis/enable` | `std_srvs/srv/SetBool` | `data: true` 使能，`false` 停车并失能 |
| `/chassis/reset_odom` | `std_srvs/srv/Trigger` | 把里程计位姿清零 |

### 5.1 `/chassis/enable`

- `data: true`：分配新的会话号并向 STM32 请求使能。
  - 成功返回 `success: true, message: "Armed"`，此后 `/cmd_vel` 才会生效。
  - 失败时 `success: false`，`message` 给出原因：

| `message` | 含义 | 处理建议 |
| --- | --- | --- |
| `Armed` | 成功 | — |
| `Already armed` | 已使能，重复请求 | 视为成功 |
| `STM32 status timed out` | 2 s 内未收到匹配的 `0x311` 应答 | **重试一次**；仍失败则查接线/终端电阻/STM32 供电 |
| `STM32 is busy or has not confirmed the last stop` | 另一控制源占用（遥控器/串口/网页） | 先释放其他控制源 |
| `Wheel target rejected by STM32` | 目标超限 | 降低 `max_rpm` |
| `STM32 could not confirm drive operation` | 驱动器故障或失联 | 查驱动器状态 |

- `data: false`：下发停车并等待 STM32 确认。
  - 确认成功返回 `success: true, message: "Motion disabled"`；
  - 未确认返回 `success: false`，此时**运动被锁定**，需要人工确认急停状态。

### 5.2 `/chassis/reset_odom`

把 `(x, y, yaw)` 归零，不影响运动状态。建议在建图开始前调用一次。

### 5.3 调用注意事项

1. **首次使能可能超时。** 实机测试中，节点启动后第一次调用返回
   `STM32 status timed out`，第二次调用成功。调用方应实现**重试逻辑**（建议重试 1–2 次，
   间隔 1 s），不要把单次失败当作链路故障。
2. **服务调用会短暂阻塞状态发布。** 使能请求最多等待 2 s、失能最多等待 1 s，
   期间执行器被占用，`/chassis/status` 会暂停发布约 1–2 s。调用方不要把这段静默误判为失联。
3. **失能后必须重新使能。** 看门狗停车、链路异常、STM32 故障都会解除使能，
   恢复运动需要重新调用 `/chassis/enable`。

---

## 6. 参数（`chassis_driver/config/chassis.yaml`）

| 参数 | 默认值 | 取值 | 说明 |
| --- | --- | --- | --- |
| `serial_port` | `/dev/chassis_can` | 串口路径 | udev 固定名；未装规则时改 `/dev/ttyCH341USB0` |
| `wheel_radius` | 0.0825 | > 0 | 轮半径（m），直线标定时微调 |
| `track_width` | 0.45 | > 0 | **等效**转向轮距（m），旋转标定时微调 |
| `max_rpm` | 10.0 | 0.1–300 | 轮速上限；现固件 CAN2 上限 10 RPM |
| `max_linear_speed` | 0.08 | > 0 | `/cmd_vel` 线速度限幅（m/s） |
| `max_angular_speed` | 0.6 | > 0 | `/cmd_vel` 角速度限幅（rad/s） |
| `cmd_vel_timeout` | 0.25 | > 0 | `/cmd_vel` 看门狗（s） |
| `status_timeout` | 0.5 | > 0 | STM32 状态帧看门狗（s） |
| `telemetry_timeout` | 0.35 | > 0 | 轮速/电流/IMU 数据新鲜度阈值（s）。固件轮速约 10 Hz、IMU 约 20 Hz |
| `control_period` | 0.05 | > 0 | 控制与里程计周期（s），0.05 对应 20 Hz |
| `publish_odom_tf` | true | bool | 上层用 EKF 融合时请设为 **false** |
| `publish_joint_states` | true | bool | 是否发布 `/joint_states` |
| `odom_source` | `encoder` | `encoder`/`command` | `command` 为开环，仅台架调试 |
| `odom_frame` | `odom` | 字符串 | 里程计坐标系名 |
| `base_frame` | `base_footprint` | 字符串 | 车体坐标系名 |
| `imu_frame` | `imu_link` | 字符串 | IMU 坐标系名 |

> 参数文件里的节点名必须与节点名 `chassis_driver` 一致，否则参数不会生效。

---

## 7. 状态码

`control_source`（驱动节点自身状态）：

| 值 | 常量 | 含义 |
| --- | --- | --- |
| 0 | `CONTROL_IDLE` | 未使能，不下发速度 |
| 1 | `CONTROL_ROS` | 已使能，正在转发 `/cmd_vel` |
| 2 | `CONTROL_WATCHDOG_STOP` | `/cmd_vel` 超时，已请求停车 |
| 3 | `CONTROL_LINK_LOST` | 状态帧超时或串口异常，已请求停车 |
| 4 | `CONTROL_STM32_FAULT` | STM32 回报非就绪状态，已请求停车 |

`stm32_state`（STM32 回报）：

| 值 | 常量 | 含义 |
| --- | --- | --- |
| 0 | `STM32_STOPPED` | 已停车 |
| 1 | `STM32_READY` | 已使能或目标已被接受 |
| 2 | `STM32_BUSY` | 忙，或上一次停车尚未确认 |
| 3 | `STM32_REJECTED` | 轮速目标被拒绝（超限） |
| 4 | `STM32_FAULT` | 驱动状态未确认 |

---

## 8. 安全策略

1. **默认失能**：节点启动后不下发任何非零速度，必须显式使能。
2. **`/cmd_vel` 看门狗**：默认 0.25 s 无新指令即停车并失能。
3. **链路看门狗**：默认 0.5 s 收不到 STM32 状态帧即停车并失能。
4. **固件侧兜底**：STM32 连续 500 ms 收不到速度帧会自行停车。
5. **限幅**：`/cmd_vel` 超出 `max_linear_speed` / `max_angular_speed` 时限幅；
   轮速超过 `max_rpm` 时等比例缩放。
6. **控制源互斥**：STM32 侧串口、网页、遥控器、CAN2 互斥。
   其他控制源正在控制时，`/chassis/enable` 返回 `success: false` 并说明原因。
7. **停车确认**：失能时等待 STM32 确认停车；未确认则锁定运动，需人工介入。
8. **急停**：车上急停优先级最高，按下后底盘立即停车。

> ✅ **v0.4.0 已修复**：串口链路异常（USB-CAN-A 被拔出、设备断开）时，
> 驱动节点**继续发布 `/chassis/status`**，并把 `control_source` 置为 `CONTROL_LINK_LOST`、
> `stm32_online` 置 `false`、`detail` 写入具体错误。`/odom` 与 `/imu/data`
> 因数据不再新鲜而自然停止发布。
>
> 该修复**尚未实机验证**，验收方法见 §10。

---

## 9. 标定流程（交付前必做）

> 前置条件：固件已烧录 v0.4.0（`0x312` 上行帧可用），否则 `/odom` 无数值可对比。

1. **架空四轮**，使能后发低速指令确认方向：
   `linear.x = +0.05` 四轮向前；`angular.z = +0.3` 左轮反转、右轮正转（车身左转）。
   同时用 `ros2 topic echo /chassis/status` 确认 `wheel_speed_tenths_rpm` 的符号与实际转向一致。
2. **直线标定**：落地直行 2 m，用卷尺量实际距离，对比 `/odom` 的 `x`，
   微调 `wheel_radius`，目标误差 ≤ 2%。
3. **旋转标定**：原地转 3 圈（1080°），对比 `/odom` 的 `yaw`，
   微调 `track_width`（等效轮距，通常大于物理轮距 0.45 m）。
4. **安全测试**：运行中 `Ctrl+C` 停掉发 `/cmd_vel` 的节点，确认 0.5 s 内刹停；
   拨动遥控器确认能立即接管。
5. **链路测试**：运行中拔掉 USB-CAN-A，确认 `/chassis/status` 仍持续发布且
   `control_source: 3`、`stm32_online: false`（v0.4.0 修复项）。

---

## 10. 快速验证命令

以下命令均在**同一个终端**执行，`timeout` 用于避免无输出时挂死。

> **v0.4.0 验收顺序**：先烧录固件 → 重新 `colcon build` → 再跑下面的命令。

```bash
source ~/chassis_ws/install/setup.bash

# 启动节点（后台，日志写文件）
ros2 run chassis_driver chassis_node --ros-args -p serial_port:=/dev/ttyCH341USB0 > /tmp/node.log 2>&1 &
sleep 3
cat /tmp/node.log                    # 预期：USB-CAN-A opened on ... Motion disabled.

# ① 状态话题（预期 ~20 Hz）
timeout 5 ros2 topic hz /chassis/status

# ② 使能（首次可能超时，重试一次）
timeout 8 ros2 service call /chassis/enable std_srvs/srv/SetBool "{data: true}"

# ③ 里程计与 IMU（v0.4.0 固件烧录后才有数）
timeout 5 ros2 topic hz /odom
timeout 5 ros2 topic hz /imu/data
timeout 5 ros2 topic echo /chassis/status

# ④ 以 0.05 m/s 直行（10 Hz 持续发布，满足 0.25 s 看门狗）
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}, angular: {z: 0.0}}"

# ⑤ 原地左转
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0}, angular: {z: 0.2}}"

# ⑥ 停车并失能
ros2 service call /chassis/enable std_srvs/srv/SetBool "{data: false}"

# ⑦ 链路测试：拔掉 USB-CAN-A 后，状态应仍持续发布
#    预期 control_source: 3、stm32_online: false、detail 含错误原因

# 收尾
pkill -f chassis_node
```

键盘遥控（需先安装）：`sudo apt install ros-foxy-teleop-twist-keyboard`
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

---

## 11. 与建图导航层对接清单

动工前请与上层确认以下 6 项，可避免大量返工：

1. **谁发布 `odom → base_footprint` 的 TF？**
   若上层使用 `robot_localization` 做轮速 + IMU 的 EKF 融合，
   必须把本 SDK 的 `publish_odom_tf` 设为 `false`，否则 TF 冲突。
2. **基座坐标系用 `base_link` 还是 `base_footprint`？**
   本 SDK 默认 `base_footprint`，可用 `base_frame` 参数修改。
3. **车体碰撞轮廓（footprint）**：建议直接用 §2.1 的 0.55 m × 0.45 m，
   并按实物留 2–5 cm 余量。
4. **期望速度与加速度上限**：当前固件上限 10 RPM ≈ 0.086 m/s，
   `max_linear_speed` 已压到 0.08 m/s。**提速需要先改固件**（见附录 B.3）。
5. **IMU 由谁发布？** 本 SDK 计划从 STM32 侧的 JY901P 转发 `/imu/data`；
   若上层自带独立 IMU 节点，需约定 `imu_frame` 避免重复发布。
6. **`/cmd_vel` 发布频率**：必须 ≥ 4 Hz（看门狗 0.25 s），建议 10–20 Hz。

Nav2 参考配置片段（`nav2_params.yaml`）：

```yaml
controller_server:
  ros__parameters:
    FollowPath:
      plugin: "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
      desired_linear_vel: 0.06          # 不超过 max_linear_speed
      lookahead_dist: 0.4
local_costmap:
  local_costmap:
    ros__parameters:
      robot_base_frame: base_footprint
      footprint: "[ [0.275, 0.225], [0.275, -0.225], [-0.275, -0.225], [-0.275, 0.225] ]"
```

---

## 附录 A：CAN2 协议（底层，调用方无需关心）

标准帧，500 kbit/s，多字节小端。

### A.1 已实现并实机验证

| CAN ID | 方向 | 负载 |
| --- | --- | --- |
| `0x310` | Jetson → STM32 | `opcode` `seq` `session(u16)` `left(i16)` `right(i16)`，单位 0.1 RPM |
| `0x311` | STM32 → Jetson | `state` `seq` `session(u16)` 保留 4 字节 |

`opcode`：0 停车、1 使能、2 更新速度。使能与停车帧的轮速字段必须为 0。
`state`：0 停车、1 就绪、2 忙、3 拒绝、4 驱动状态未确认。

**会话与序号校验**：驱动节点每次使能分配随机 `session`（1–65535），
每帧 `seq` 递增；STM32 的 `0x311` 应答必须同时匹配 `session` 和 `seq` 才被接受。
这可以防止上一次会话的残留帧被误认为当前应答。

STM32 侧限制：CAN2 目标轮速绝对值 ≤ 100（10 RPM），且不超过驱动器限速。

### A.2 v0.4.0 已实现（待烧录验证）

| CAN ID | 方向 | 实际频率 | 负载 |
| --- | --- | --- | --- |
| `0x312` | STM32 → Jetson | 约 10 Hz | 四轮实际轮速 `LF, LR, RF, RR`（4 × int16，0.1 RPM，**车体前进为正**） |
| `0x313` | STM32 → Jetson | 约 10 Hz | 四轮实际电流（同序，4 × int16，0.1 A） |
| `0x314` | STM32 → Jetson | 约 20 Hz | JY901P `roll, pitch, yaw`（3 × int16 原始值）+ `data[6]` 读取状态 |
| `0x315` | STM32 → Jetson | 约 20 Hz | JY901P `gx, gy, gz`（3 × int16 原始值）+ 状态 |
| `0x316` | STM32 → Jetson | 约 20 Hz | JY901P `ax, ay, az`（3 × int16 原始值）+ 状态 |

**频率说明**：轮速/电流复用现有 SDO 轮询循环（每 12.5 ms 一步，四轮 × 两种数据 = 8 步），
一轮约 100 ms，因此实际约 10 Hz，**不是**早期文档写的 50 Hz。
IMU 由独立定时器按 50 ms 周期读取，约 20 Hz。

**实现要点**：

- 轮速与电流的符号由固件乘以 `forward_sign[]` 换算成「车体前进为正」，
  驱动节点不再做二次映射。
- `0x312` / `0x313` **仅在四轮全部读取成功时才发送**，避免驱动节点
  把新旧数据混在一帧里积分。
- 遥控器或串口控制台占用驱动总线时，SDO 轮询暂停，轮速/电流帧随之停发；
  驱动节点会在 `telemetry_timeout` 后把 `odom_valid` 置 false。
- 原始值换算：角度 = `raw × 180/32768` 度；角速度 = `raw × 2000/32768` °/s；
  加速度 = `raw × 16/32768` g。
- `0x317`（磁场）未实现，`/imu/data` 不含磁力计数据。

---

## 附录 B：已知限制

### B.1 功能依赖

1. `/odom`、`/imu/data`、`/joint_states`、轮速与电流字段依赖固件 v0.4.0 上行帧，
   **需重新编译烧录后生效**。
2. `/cmd_vel` 下发控制**尚未实机验证车轮实际转动**（使能与状态已验证）。

### B.2 链路异常处理（v0.4.0 已修复，待验证）

v0.3.0 及之前：串口链路出错时定时器回调提前返回，`/chassis/status` 完全停止发布，
上层无法从状态话题得知失联。

v0.4.0：链路出错时记录一次错误日志、解除使能，并**继续发布状态**，
`control_source` 置 `CONTROL_LINK_LOST`、`stm32_online` 置 `false`、
`detail` 写入具体错误。`/odom` 与 `/imu/data` 因数据不新鲜而停止发布。

该修复尚未实机验证，验收方法见 §10 第 ⑦ 项。

### B.3 速度限制

固件 CAN2 限速 10 RPM（约 0.086 m/s），远低于导航常用速度。
提速需同时修改固件 `CAN2_MAX_TENTHS_RPM` 与本包 `max_rpm` 参数。
节点启动时若 `max_rpm` 超过固件上限会打印警告。

### B.4 精度与标定

1. 四轮差速转弯滑移大，航向精度依赖 IMU 融合
   （建议上层使用 `robot_localization`，并把 `publish_odom_tf` 设为 `false`）。
2. 轮向与左右侧映射需用 `JOG` 实车标定确认，历史文档存在不一致。
   固件已按 `forward_sign[]` 换算符号，但**该数组本身需实车确认**。
3. 轮速帧约 10 Hz，低于 `/odom` 的 20 Hz 发布率，两次遥测之间速度保持不变。
   高速运动时里程计平滑度会受影响。

### B.5 部署约束

1. 驱动节点与 Python 版 `chassis_bridge` 争用同一串口，**不可同时运行**。
2. 未安装 udev 规则时，默认 `serial_port: /dev/chassis_can` 不存在，节点启动即退出。
3. CH341 的 VID/PID（`1a86:7523`）与部分雷达相同，多设备时需按物理口路径绑定。

---

## 附录 C：变更记录

| 版本 | 日期 | 变更 |
| --- | --- | --- |
| 0.4.0 | 2026-12-15 | 修复链路异常时停止发布状态；固件补 `0x312`–`0x316` 上行帧；`telemetry_timeout` 调至 0.35 s 匹配实际帧率 |
| 0.3.0 | 2026-12-15 | 实机验证使能与状态话题；新增 §5.3 调用注意事项、§11 对接清单、附录 B.2 链路缺陷说明、`detail` 取值表 |
| 0.2.0 | 2026-12-14 | 初版：C++ 驱动节点、接口包、URDF、CAN2 v2 协议草案 |
