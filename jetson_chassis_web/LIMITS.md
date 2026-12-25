# 底盘限速与转向核对

## 当前生效路径

| 位置 | 参数或逻辑 | 作用 |
|---|---|---|
| 网页 ui.js、index.html | 25% / 50% / 100% | 手动档位。摇杆中心有死区，未推满时按幅度缩放 |
| 网关 bridge.py、follow.py | FULL_SPEED = 1.50 | 手动三档 0.375 / 0.75 / 1.50 m/s。斜推按两轴绝对值之和缩放。手动角速度上限 0.6 rad/s |
| 网关 follow.py | LIMITS、config、Vision.command | 自动前进 0.02～1.10 m/s，默认 1.10。转向 0.1～0.6 rad/s，默认 0.6。临时 YAML 限制跟随节点，网关再校验输出。禁止自动倒车 |
| person_follower/config/follower.yaml | max_linear_speed、max_angular_speed | 桌面独立启动上限 0.60 m/s、0.80 rad/s。网页使用临时参数覆盖，底盘仍有独立限幅 |
| person_follower/controller.py | 网页线速度 PD 1.20 / 0.08，角速度 PD 1.35 / 0.12 | 默认目标距离 1.25 m，死区 0.15 m。超过 1.40 m 才请求前进。稳定直行、距离不变时约 2.32 m 才达到 1.10 m/s 请求值 |
| 同上 | max_linear_accel / max_linear_decel / max_angular_accel | 网页 0.80 m/s²、1.50 m/s²、1.50 rad/s²。近人加快制动，前方障碍直接禁止前进 |
| 同上 | bearing_deadband_deg、turn_slowdown_angle_deg | 偏角死区 4°，转弯降速至 35° 时保留 15% 前进比例。网页目标不确定时线速度和角速度指令归零 |
| chassis_driver/config/chassis.yaml | max_linear_speed、max_angular_speed、max_rpm | 1.50 m/s、0.6 rad/s、174 RPM。裸节点未加载 YAML 时仍默认 0.08 m/s、10 RPM、swap_sides=false |
| chassis_driver/src/chassis_node.cpp | session_rpm_ | 每次使能取配置与 STM32 应答上限中较小值。旧版按 10 RPM。配置允许 0.1～300 RPM，配置范围不等于运行上限 |
| chassis_driver/include/chassis_driver/kinematics.hpp | inverseKinematics | 轮半径 0.0825 m、轮距 0.45 m。左右轮速度为 v ± 0.225ω，超限时等比例缩小。直行 1.50 m/s 约 173.6 RPM，转弯时前进速度可能更低 |
| STM32_Code/User/MOTOR_ZLAC8015D/ZLAC8015D_Console.c | CAN2_MAX_TENTHS_RPM | 1740 即 174 RPM。超出会停车并返回 REJECTED。新固件须烧录后才生效 |
| 同上 | chassis_max_rpm[0..1] | 使能时从两台 ZLAC8015D 读取最高轮速，逐侧检查。未实车使能读取，具体值未知 |
| MOTOR_ZLAC8015D.c | MAX_VELOCITY 0x2008、0x6083、0x6084 | 驱动器速度上限寄存器，速度模式加速 500 ms、减速 250 ms。时间影响响应，不是最高速度 |

## 协议、保护与其他控制路径

新固件的 0x311 READY 应答在第 4、5 字节（从 0 计）按小端回传两驱动器和 CAN2 共同允许的轮速，单位 0.1 RPM。第 6、7 字节为 0x50、0x46。旧报文无该标识时按 10 RPM 处理。查看 `journalctl -u chassis-can.service` 中的 `CAN2 wheel limit` 核对使能时协商结果。

本车配置 swap_sides=true，在 CAN 边界同时交换左右目标和反馈轮组。不要再在摇杆或跟随控制器反转一次。前后轮通道顺序未做现场复核。

自动跟随本机超时为速度 0.20 s、识别状态 0.65 s、彩色图 0.50 s、识别图 0.60 s。超时先发零速，持续 1 s 退出。控制器的人距制动阈值 0.70 m，中央障碍检测阈值 0.50 m、面积占比 8%。驱动速度看门狗 0.25 s、应答超时 0.50 s，STM32 保活 0.50 s。建议保留这些保护。

未参与网页控制的旧路径包括 Python chassis_bridge 的 10 RPM、串口 MOV/DRV 的 300 RPM、独立 JOG 的 1000 RPM 输入校验和 SBUS 的 20～200 RPM、300 RPM/s 斜率。修改它们不会提高网页或 ROS 跟随速度。
