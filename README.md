# 四轮差速移动底盘

这是一台用 STM32 控制的四轮小车底盘。四个轮子都是轮毂电机，没有转向机构，转弯靠左右两侧轮子转速不一样。它可以用航模遥控器开，也可以在电脑、浏览器或安卓手机上用摇杆开；接上 Jetson 后还能作为 ROS 2 底盘使用，并用深度相机自动跟人走。

<img width="480" alt="底盘实物" src="https://github.com/user-attachments/assets/6649d433-1df2-4375-9aaf-359899262d0a" />

https://github.com/user-attachments/assets/aa25f20a-7cc1-4d25-9e58-d330c2134458

https://github.com/user-attachments/assets/2fb8825d-7714-41e3-8773-4b64c432ea57

<img width="480" alt="46a14f5107fc519335d411132e3575ca" src="https://github.com/user-attachments/assets/e6135271-9eb4-4d0c-aa85-71e396c774ac" />

<img width="480" alt="46d63302b295200788bfc93066ff4ce4" src="https://github.com/user-attachments/assets/c0f4334d-c049-43db-8ec0-44b4f7916eee" />

## 能做什么

- **用遥控器开**：用一台 TX16S 遥控器，摇杆推得越多车走得越快。斜着推可以边走边转，只左右推就在原地打转。
- **在电脑、浏览器、手机上开**：做了三个控制端（Qt 桌面程序、网页、安卓 App），用的是同一套串口命令。
- **实时看车的状态**：网页上能看到车身姿态的 3D 模型、四个电机的电流和实际转速。
- **单独调一个轮子**：串口发一条命令就能让任意一个轮子按指定转速转几秒，装车和排查故障时很方便。
- **当 ROS 2 底盘用**：Jetson 通过 USB-CAN-A 接到主控的 CAN2，[chassis_ros2_sdk](chassis_ros2_sdk/README.md) 提供标准的 `/cmd_vel`、`/odom`、`/imu/data`、TF 和底盘状态，可以直接接建图导航。
- **自动跟人**：[person_follower_ros2](person_follower_ros2/README.md) 用 Orbbec Gemini 305 深度相机 + YOLO11n（TensorRT FP16）识别并锁定前方的人，保持距离跟着走，已在实车上跑通。

## 安全设计

小车失控会撞人撞东西，所以这个项目大部分精力花在了"出问题时车能不能停下来"：

- **信号断了就停**：控制端每 100 毫秒发一次心跳，底盘 500 毫秒内没收到就停车。遥控器信号丢了也会马上停。
- **ROS 端也有两道看门狗**：`chassis_driver` 0.25 秒收不到 `/cmd_vel`、0.5 秒收不到 STM32 应答就停车并解除使能；STM32 侧 500 毫秒收不到 CAN2 速度帧也会自己停车。节点启动后默认不使能，必须显式调用 `/chassis/enable`。
- **不会突然窜出去**：速度是一点点加上去、一点点减下来的。要倒车时，先减到零再反着转。
- **松手慢慢停**：在网页上松开摇杆后，车在 0.32 秒内平滑减速到零，不会急刹。
- **同一时间只听一个人的**：遥控器、电脑（串口/网页）和 ROS（CAN2）不能同时控制，正在控制的一方停车后，另一方才能接手。因为故障或遥控数据异常停车后，必须先把摇杆回中一次才能重新开，避免车自己再动起来。
- **原地转圈时盯着陀螺仪**：陀螺仪 0.3 秒没有读数就停车。
- **ROS 端先限速**：固件把 CAN2 下发的轮速限制在 10 RPM（约 0.086 m/s），超限的目标会被拒绝并停车。要提速需要同时改固件 `CAN2_MAX_TENTHS_RPM` 和驱动参数，见 [person_follower_ros2/README.md](person_follower_ros2/README.md) “阶段 3”。

## 系统组成

```mermaid
flowchart LR
    RC["TX16S 遥控器"] -->|"SBUS · USART2"| MCU["STM32F407 主控"]
    PC["电脑 / 浏览器 / 安卓手机"] -->|"串口 UART4 · 115200"| MCU
    CAM["Orbbec Gemini 305 深度相机"] -->|"USB 3.0"| JET["Jetson AGX Xavier · ROS 2 Foxy"]
    JET -->|"USB"| UCAN["USB-CAN-A"]
    UCAN <-->|"CAN2 · 500 kbit/s"| MCU
    IMU["JY901P 姿态传感器"] -->|"I²C1"| MCU
    MCU -->|"CAN1 · CANopen · 500 kbit/s"| D1["1 号驱动器 · 右侧两轮"]
    MCU -->|"CAN1 · CANopen · 500 kbit/s"| D2["2 号驱动器 · 左侧两轮"]
```

| 部件 | 说明 |
| --- | --- |
| 主控 | BH_F407 开发板（STM32F407ZGT6） |
| 电机驱动 | 两台 ZLAC8015D V4 双通道驱动器，每台带一侧的两个轮子，通过 CANopen 控制 |
| 遥控 | TX16S 遥控器，接收机输出 SBUS，经板载反相器接到 `PA3 / USART2` |
| 姿态传感器 | JY901P，接在 I²C1（`PB6` 时钟、`PB7` 数据），地址 `0x50` |
| 控制端串口 | UART4（板上 H2 口），115200、8N1 |
| ROS 上位机 | Jetson AGX Xavier（Ubuntu 20.04 / JetPack 5.1 / ROS 2 Foxy） |
| CAN 适配器 | Waveshare USB-CAN-A（CH340），接主控 CAN2（`PB12` RX、`PB13` TX），500 kbit/s |
| 深度相机 | Orbbec Gemini 305，接 Jetson 的 USB 3.0 口，用于自动跟人 |

四个轮子的编号：

| 编号 | 位置 |
| --- | --- |
| `1L` | 右后 |
| `1R` | 右前 |
| `2L` | 左前 |
| `2R` | 左后 |

每个轮子往前转是正转还是反转，由固件里的 [`forward_sign`](STM32_Code/User/MOTOR_ZLAC8015D/ZLAC8015D_Console.c) 决定。重新接线后，要用 `JOG` 逐个轮子确认一遍方向。

## 项目结构

| 目录 | 内容 |
| --- | --- |
| [STM32_Code](STM32_Code) | STM32 固件（Keil 工程）。核心代码在 [MOTOR_ZLAC8015D](STM32_Code/User/MOTOR_ZLAC8015D)，包括电机驱动、差速控制、遥控接入、串口命令和给 ROS 用的 CAN2 协议 |
| [ChassisControl](ChassisControl/README.md) | Python + Qt 桌面控制程序，用方向按钮控制 |
| [ChassisControlWeb](ChassisControlWeb/README.md) | 网页控制端，打开就能用，不用安装。有虚拟摇杆、姿态显示和电机数据 |
| [ChassisControlAndroid](ChassisControlAndroid) | 安卓 App，把网页控制端打包进去，通过 USB 串口连接底盘 |
| [STM32_Code/tests](STM32_Code/tests) | 在电脑上运行的测试，不接硬件也能测控制逻辑 |
| [chassis_ros2_sdk](chassis_ros2_sdk/README.md) | ROS 2 Foxy 底盘 SDK：`chassis_driver`（C++ 驱动节点）、`chassis_interfaces`（状态消息）、`chassis_description`（URDF / TF），接口规范见 [API_SPEC.md](chassis_ros2_sdk/docs/API_SPEC.md) |
| [person_follower_ros2](person_follower_ros2/README.md) | 视觉自动跟人功能包：检测、锁人跟踪、深度测距、差速控制，以及一键测试脚本。设计见 [DESIGN.md](person_follower_ros2/docs/DESIGN.md)，调参见 [TUNING.md](person_follower_ros2/docs/TUNING.md)，交接说明见 [HANDOVER.md](person_follower_ros2/HANDOVER.md) |

## 怎么跑起来

**编译烧录**

1. 用 Keil MDK 5 打开 [Project.uvprojx](STM32_Code/Project/RVMDK（uv5）/Project.uvprojx)，选择 `BH_F407` 目标（ARM Compiler 5.06）。
2. 点 Build，生成的固件在 `STM32_Code/Output/Project.hex`。如果提示缺少目录，在 `STM32_Code` 下新建 `Output` 和 `Listing` 两个文件夹。
3. 用调试器烧录到板子上。

**第一次试车**

1. 先把车架起来，四个轮子离地。
2. 串口发 `STA`，确认两台驱动器都有回应，故障码为 0。
3. 用 `JOG` 一个一个转轮子，确认方向都对。
4. 架空试一遍前进、后退、左转、右转和松手停车，没问题再放到地上低速试。

详细步骤见 [ChassisControl/README.md](ChassisControl/README.md)。

## 怎么开车

**遥控器**：打开遥控器，推摇杆就能开。左右推（CH1）控制转向，前后推（CH2）控制前进后退，CH3 调速度档位。

| 通道 | 作用 | 数值 |
| --- | --- | --- |
| CH1 | 左转 / 右转 | 最左 174，回中 992，最右 1811 |
| CH2 | 前进 / 后退 | 最前 1811，回中 992，最后 174 |
| CH3 | 速度档位 | 最低档 174，最高档 1811 |
| CH4 | 没有使用 | 最左 182，回中 992，最右 1801 |
| CH5 | 没有使用 | 关 191，开 1792 |

**电脑 / 浏览器**：Windows 上双击 [ChassisControl/run.cmd](ChassisControl/run.cmd) 打开桌面程序，或者用 Edge、Chrome 打开 [ChassisControlWeb/index.html](ChassisControlWeb/index.html)。选择连接底盘的 COM 口，按住方向键或拖动摇杆就能开，松手就停。

**串口命令**：用串口助手也能直接控制（115200、8N1，每条命令以回车或换行结束）。切换到串口助手之前，先关掉其他占用这个串口的程序。

| 命令 | 作用 |
| --- | --- |
| `STA` | 停车状态下查询两台驱动器的状态、故障码和转速 |
| `STP` | 停车 |
| `JOG 1L 5 0.5` | 让 `1L` 以 5 RPM 转 0.5 秒 |
| `JOG 1L 5 0.5 2R -5 1` | 多个轮子同时点动，各自计时 |
| `MOV FWD 6` | 整车以 6 RPM 动作，可选 `FWD` 前进、`REV` 后退、`LEFT` 原地左转、`RIGHT` 原地右转 |
| `DRV 20 10` | 持续设定两侧轮速（-300 到 300 RPM），第一个数给 1 号驱动器（右侧），第二个数给 2 号驱动器（左侧） |
| `KEEP` | 心跳，行驶中每 100 毫秒发一次 |
| `ACC` | 停车状态下读取四个轮子驱动器里设定的加速时间（毫秒） |

所有单轮、多轮点动命令见 [串口电机调试命令](STM32_Code/Doc/串口电机调试命令.md)。

## 用 ROS 2 控制（Jetson）

固件里已经包含 CAN2 协议：`0x310` 接收速度命令、`0x311` 回应答，并周期上报 `0x312`–`0x316`（四轮轮速、四轮电流、JY901P 角度/角速度/加速度）。烧录本仓库的固件后，把 [chassis_ros2_sdk](chassis_ros2_sdk) 里的三个包拷到 Jetson 的 `~/chassis_ws/src`：

```bash
cd ~/chassis_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch chassis_driver chassis.launch.py

# 另一个终端：使能后用 /cmd_vel 开车（需要持续发布，建议 10–20 Hz）
ros2 service call /chassis/enable std_srvs/srv/SetBool "{data: true}"
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}}"
```

| 接口 | 类型 | 说明 |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 订阅，只用 `linear.x` 和 `angular.z` |
| `/odom` | `nav_msgs/msg/Odometry` | 由四轮实际转速积分，20 Hz |
| `/imu/data` | `sensor_msgs/msg/Imu` | JY901P 数据，约 20 Hz |
| `/chassis/status` | `chassis_interfaces/msg/ChassisStatus` | 使能状态、链路、轮速、电流、故障说明，20 Hz |
| `/chassis/enable` | `std_srvs/srv/SetBool` | 使能 / 停车并失能（首次可能超时，重试一次） |
| `/chassis/reset_odom` | `std_srvs/srv/Trigger` | 里程计清零 |

udev 规则、参数、状态码和标定流程见 [chassis_ros2_sdk/README.md](chassis_ros2_sdk/README.md) 和 [API_SPEC.md](chassis_ros2_sdk/docs/API_SPEC.md)。

> [!IMPORTANT]
> Jetson 上常驻的底盘驱动跑在 `ROS_DOMAIN_ID=67` + `ROS_LOCALHOST_ONLY=1`，新开的终端和节点要先 `export ROS_DOMAIN_ID=67 ROS_LOCALHOST_ONLY=1`，否则看不到底盘话题。同一个 USB-CAN 串口只能有一个驱动在用。

## 自动跟人

[person_follower_ros2](person_follower_ros2/README.md) 订阅深度相机的彩色和深度图，用 YOLO11n 找人、锁定正前方的人，融合深度和检测框估计距离，再用 PD 控制器发 `/cmd_vel` 给 `chassis_driver`。人走远了就跟上，靠太近、前方有障碍或人走出画面就平稳停车。

部署大致分三步，详细步骤见它的 README：

1. 在 Windows 电脑上用 [export_yolo11_onnx.py](person_follower_ros2/scripts/export_yolo11_onnx.py) 导出 `yolo11n.onnx`（模型文件不入库）。
2. 在 Jetson 上用 [build_trt_engine_jetson.sh](person_follower_ros2/scripts/build_trt_engine_jetson.sh) 编成 FP16 TensorRT 引擎，用 [install_orbbec_ros2_foxy.sh](person_follower_ros2/scripts/install_orbbec_ros2_foxy.sh) 装相机驱动。
3. 把 `person_follower` 包拷到 `~/chassis_ws/src` 编译，用一键脚本 [follow_test.sh](person_follower_ros2/scripts/follow_test.sh) 测试：

```bash
~/Desktop/follow_test.sh test      # 不启底盘，只验证相机、检测、锁人和测距
~/Desktop/follow_test.sh real      # 启动底盘，车会真的动（5 秒倒计时）
~/Desktop/follow_test.sh monitor   # 节点已在运行时，只开 rviz2 和状态输出
```

实测视觉帧率 26–32 FPS（开着 rviz2）。第一次实车跟随一定要先把车架空试一遍。参数都在 [follower.yaml](person_follower_ros2/person_follower/config/follower.yaml)，改完要重启节点。

## 其他

固件是在一套已有的 STM32F407 底盘板工程上改的，原来的说明保留在 [ReadMe.txt](STM32_Code/ReadMe.txt)（用 GB 2312 编码打开）。第三方代码保留各自原来的版权和许可声明。
