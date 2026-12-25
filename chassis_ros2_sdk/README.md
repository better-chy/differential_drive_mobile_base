# chassis_ros2_sdk

四轮差速底盘的 ROS 2 Foxy SDK（Jetson AGX Xavier / Ubuntu 20.04 / aarch64）。

- **接口规范（给调用方看）**：[`docs/API_SPEC.md`](docs/API_SPEC.md)
- **固件改动**：已合入主固件 [`STM32_Code/User/MOTOR_ZLAC8015D/ZLAC8015D_Console.c`](../STM32_Code/User/MOTOR_ZLAC8015D/ZLAC8015D_Console.c)
- 本目录是**本地 staging 区**，部署时整体拷贝到 Jetson 的工作空间。

## 包结构

| 包 | 语言 | 作用 |
| --- | --- | --- |
| `chassis_interfaces` | `.msg` | 自定义消息 `chassis_interfaces/msg/ChassisStatus`，调用方只需依赖它 |
| `chassis_description` | xacro + Python launch | URDF 车体模型与静态 TF（`base_footprint` / `base_link` / `imu_link` / `lidar_link`） |
| `chassis_driver` | **C++** | 驱动节点：USB-CAN-A 串口协议、CAN2 编解码、差速运动学、里程计、IMU、状态、看门狗 |
| `docs/` | Markdown | `API_SPEC.md` 接口规范（不是 ROS 包，colcon 自动跳过） |

## v0.4.0 改了什么

1. **修复链路异常时停止发状态**（`chassis_node.cpp`）：USB-CAN-A 掉线时
   `/chassis/status` 现在继续发布，`control_source` 置 `LINK_LOST`，
   上层能明确得知底盘失联。
2. **固件补 `0x312`–`0x316` 上行帧**（`ZLAC8015D_Console.c`）：
   四轮轮速、四轮电流、JY901P 角度/角速度/加速度，`/odom` 和 `/imu/data` 才真正有数据。
3. **`telemetry_timeout` 从 0.2 s 调到 0.35 s**：匹配固件实际帧率
   （轮速约 10 Hz、IMU 约 20 Hz），避免误判数据失效。
4. **CAN2 轮速上限协商与左右侧映射（最新更新）**：
   - `chassis_node` 在 `0x311` READY 应答中解析固件回报的共同轮速上限（字节 4–5 小端 0.1 RPM，字节 6–7 标识 `0x50, 0x46`），与 `max_rpm` 取较小值作为本次使能上限；旧版未带标识的固件自动按 10 RPM 兜底。
   - `chassis.yaml` 默认配置 `swap_sides: true`、`max_rpm: 174.0`、`max_linear_speed: 1.5`，在 CAN 边界统一适配 1 号驱动器位于右侧的接线。完整限速核对见 [`../jetson_chassis_web/LIMITS.md`](../jetson_chassis_web/LIMITS.md)。

## 部署

### 1. 烧录固件（Windows，Keil）

CAN2 协议和遥测上行帧已经合入仓库根目录的
[`STM32_Code/User/MOTOR_ZLAC8015D/ZLAC8015D_Console.c`](../STM32_Code/User/MOTOR_ZLAC8015D/ZLAC8015D_Console.c)，
用 Keil MDK5 打开 `STM32_Code/Project/RVMDK（uv5）/Project.uvprojx` 编译并烧录即可。

> ⚠️ **本机没有 ARM 工具链，固件改动未做编译验证**。改动遵循「只加新代码、
> 不动现有逻辑」原则，但首次编译如有报错请把日志发回。

### 2. 部署 ROS 2 包（Jetson）

```bash
# 拷贝 chassis_interfaces chassis_description chassis_driver docs 到 Jetson
mkdir -p ~/chassis_ws/src
cd ~/chassis_ws
colcon build --symlink-install
source install/setup.bash          # 每个新终端都要执行
```

串口设备名固定（推荐，避免与雷达抢号）：

```bash
sudo cp ~/chassis_ws/src/chassis_driver/udev/99-chassis-can.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
sudo usermod -aG dialout "$USER"     # 重新登录后生效
```

未装 udev 规则时，`chassis.yaml` 默认的 `/dev/chassis_can` 不存在，
需改成 `/dev/ttyCH341USB0` 或启动时用 `-p serial_port:=...` 覆盖。

## 验证状态（2026-12-15）

| 能力 | 状态 |
| --- | --- |
| 编译（3 包，GCC 9.4 / Foxy） | 通过，0 error |
| `/chassis/enable` 使能 | **已实机验证**（首次调用可能超时，重试即成功） |
| `/chassis/status` 状态 | **已实机验证**，20.005 Hz |
| 链路异常时持续上报状态 | **待验证**（v0.4.0 修复） |
| `/odom`、`/imu/data`、`/joint_states`、TF | **待验证**（需先烧录固件） |
| `/cmd_vel` 下发 | **未验证**，车轮实际转动未确认 |

> 完整说明见 [`docs/API_SPEC.md`](docs/API_SPEC.md) §1.1，验收步骤见 §10。

## 与 Python 版 `chassis_bridge` 的关系

Jetson 上原有的 Python 包 `chassis_bridge` 与本 SDK 的 `chassis_driver` **功能重叠**，
两者会争用同一个 USB-CAN 串口，**不要同时运行**。二选一：

- 保留 `chassis_bridge`（仅 `/cmd_vel` + `/chassis/enable`），后续在其上补里程计；
- 或停用 `chassis_bridge`，改用本 SDK 的 `chassis_driver`（接口更全）。

## 当前限制（重要）

1. **固件必须重新烧录**，`/odom` 与 `/imu/data` 才有数据。
   台架调试可临时用 `odom_source: command`（开环，**不可用于建图导航**）。
2. **轮速帧约 10 Hz**，低于 `/odom` 的 20 Hz 发布率，两次遥测之间速度保持不变。
   高速运动时里程计平滑度会受影响。
3. **固件 CAN2 限速与协商**：最新固件已将 `CAN2_MAX_TENTHS_RPM` 提升到 **1740（174 RPM，约 1.50 m/s）** 并在使能时自动协商两台驱动器的共同上限；未重刷旧固件时驱动仍会自动按 10 RPM 限速兜底。
4. **轮向与左右侧映射**需用 `JOG` 逐轮标定后再确认，文档中记录的约定存在历史不一致。
   固件已按 `forward_sign[]` 换算符号，但该数组本身需实车确认。

## 后续待办

- [ ] Keil 编译并烧录固件 v0.4.0
- [ ] Jetson 重新 `colcon build`，确认 `tick()` 修复编译通过
- [ ] 实机验证 `/cmd_vel` 下发与车轮转向（架空四轮）
- [ ] 验证 `/odom`、`/imu/data` 有数据且符号正确
- [ ] 拔掉 USB-CAN-A 验证状态持续上报
- [ ] 上地标定 `wheel_radius` 与等效 `track_width`
