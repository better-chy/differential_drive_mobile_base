# STM32 四轮差速底盘控制

STM32F407 驱动四个固定轮毂电机，通过左右轮组的速度差转向。Windows 上的 Python Qt 工具提供方向按钮、速度设置和状态回报。开发和排故时，也可以直接用串口助手查询驱动器、单独点动任意一路，或同时测试多路电机。

## 实物展示

<img width="480" alt="微信图片_20261210051848_112_54" src="https://github.com/user-attachments/assets/6649d433-1df2-4375-9aaf-359899262d0a" />

https://github.com/user-attachments/assets/aa25f20a-7cc1-4d25-9e58-d330c2134458

## 系统连接

```mermaid
flowchart LR
    PC["Qt 上位机 / 串口助手"] -->|"UART4 · 115200 8N1"| MCU["BH_F407 · STM32F407"]
    MCU -->|"CAN1 · 500 kbit/s"| LEFT["ZLAC8015D V4 · 节点 1 · 左侧两轮"]
    MCU -->|"CAN1 · 500 kbit/s"| RIGHT["ZLAC8015D V4 · 节点 2 · 右侧两轮"]
```

| 接口或编号 | 用途 |
| --- | --- |
| UART4 / H2 | 串口调试和 Qt 控制，电脑上的 COM 号以设备管理器为准 |
| CAN1 | 通过 CANopen 操作两台双通道驱动器 |
| `1L`、`1R` | 1 号驱动器的两个通道，接左侧两轮 |
| `2L`、`2R` | 2 号驱动器的两个通道，接右侧两轮 |

前进、后退时左右两侧同速，左转时左侧半速，右转时右侧半速。每路电机的实际正向由固件中的 `forward_sign` 决定。调换相同节点下的两个通道时，按实物接线重新确认轮向。 [底盘控制与轮向配置](STM32_Code/User/MOTOR_ZLAC8015D/ZLAC8015D_Console.c)

## 编译与烧录

1. 使用 Keil MDK 5 打开 [Project.uvprojx](STM32_Code/Project/RVMDK（uv5）/Project.uvprojx)，选择 `BH_F407` 目标。工程配置使用 ARM Compiler 5.06，设备为 `STM32F407ZGTx`。
2. 执行 **Build**，固件文件生成在 `STM32_Code/Output/Project.hex`。如果工具要求输出目录，在 `STM32_Code` 下新建 `Output` 和 `Listing`。
3. 按板子的调试器配置烧录。首次通电测试时将四轮架空，先用 `STA` 确认两台驱动器应答、故障码为零，再用 `JOG` 逐轮核对前进方向。 [轮向标定与试车](ChassisControl/README.md)

## 操作底盘

### TX16S 手柄

接收机的 SBUS 信号经板载反相器进入 `PA3 / USART2`。CH1 控制转向，CH2 控制前后，CH3 将满杆轮速上限从 5 RPM 调到 10 RPM。只拨 CH1 时原地转向，同时拨 CH1 和 CH2 时按比例差速。CH4 和 CH5 闲置。

收到有效的摇杆指令即可启动遥控。正常遥控时，目标轮速每 50 毫秒最多改变 15 RPM。摇杆回中后，目标轮速逐步降到零，然后驱动器退出运行使能。SBUS 失联、驱动异常或收到 `STP` 时直接下发停车命令。因失联停车且驱动器确认停车后，信号恢复时直接处理新的有效摇杆指令。通道数据越界、驱动异常或收到 `STP` 时，停车后需要摇杆回中一次才能恢复遥控。手柄和串口互斥，当前控制源停车后另一方才能控制。

### Qt 上位机

Qt 上位机位于独立工程 [ChassisControl](ChassisControl/README.md)。依赖安装和启动方式见该工程说明，Windows 启动入口为 [run.cmd](ChassisControl/run.cmd)。浏览器摇杆上位机位于独立工程 [ChassisControlWeb](ChassisControlWeb/README.md)，用桌面版 Edge 或 Chrome 打开其中的 `index.html`。

选择连接到 UART4 的 COM 口。按住方向按钮移动，松开按钮或切出窗口时发送停车命令。界面上的速度对应每侧目标轮速，左右转采用两侧等速反向的原地转向。

### 串口调试

使用 `115200、8N1`，每条命令以回车或换行结束。Qt 界面和串口助手切换使用时，先释放串口。

| 示例 | 作用 |
| --- | --- |
| `STA` | 在停车后查询两台驱动器的状态、故障码和实际转速 |
| `STP` | 向两台驱动器发停车命令并查询确认 |
| `JOG 1L 5 0.5` | 按正向 5 RPM 点动 `1L` 0.5 秒 |
| `JOG 1L 5 0.5 2R -5 1` | 两路分别按各自的转向、转速和时长点动 |
| `MOV LEFT 6` | 逻辑左侧目标 6 RPM、右侧目标 -6 RPM，执行原地转向 |
| `DRV 20 10` | 连续设置两侧目标为 20 RPM 和 10 RPM，运行中可直接更新 |

整车动作可选 `FWD`、`REV`、`LEFT`、`RIGHT`。收到 `MOV OK` 后，Qt 每 100 毫秒发送一次 `KEEP`。浏览器摇杆通过 `DRV` 设置两侧 -300 至 300 的整数目标轮速，收到 `DRV OK` 后每 100 毫秒更新轮速或发送 `KEEP`。活动控制中的 `DRV 0 0` 将目标置零并保持使能，松手由上位机发送 `STP` 退出运行使能。STM32 连续 500 毫秒未收到保活时会下发停车。`JOG` 与整车动作互斥，各点动通道独立计时。 [可复制的单轮和多轮命令](STM32_Code/Doc/串口电机调试命令.md)

## 工程目录

| 路径 | 内容 |
| --- | --- |
| [STM32_Code/User/MOTOR_ZLAC8015D](STM32_Code/User/MOTOR_ZLAC8015D) | CANopen 电机驱动、底盘差速和串口命令 |
| [STM32_Code/Bsp](STM32_Code/Bsp) | CAN、UART、定时器等板级外设驱动 |
| [STM32_Code/Libraries](STM32_Code/Libraries) | CMSIS 和 STM32F4 标准外设库 |
| [STM32_Code/Project](STM32_Code/Project) | Keil 工程及目标配置 |
| [STM32_Code/Doc](STM32_Code/Doc) · [STM32_Code/tests](STM32_Code/tests) | 调试说明与主机侧测试 |
| [ChassisControl](ChassisControl) · [ChassisControlWeb](ChassisControlWeb) · [ChassisControlAndroid](ChassisControlAndroid) | Qt 桌面、Web 浏览器与 Android USB 上位机 |

默认 Keil 目标同时支持串口和 SBUS 底盘控制。需要按秒查看 CH1–CH5 原始值时，可在 Keil 工程中把 `SBUS_CHASSIS_CONTROL` 换成 `SBUS_UART_DIAGNOSTIC` 后重新编译。JY901P 带有独立诊断入口，启用方式见固件的条件编译配置。 [固件入口](STM32_Code/User/main.c)

原工程也保留了 [ReadMe.txt](STM32_Code/ReadMe.txt)，使用 GB 2312 重新打开即可阅读旧说明。第三方代码沿用各文件中的原版权和许可声明。

# CH通道和摇杆映射关系

CH01 :控制左转和右转 最左 174  回中992 最右1811
CH02 :控制前进和后退 最前 1811 回中992 最后174
CH03 :控制速度倍增率 一倍率 174 最高倍率 1811
CH04 :闲置 最左 182  回中992 最右1801
CH05 :闲置 关闭191 开启1792

# 底盘电机序号
1L 右后
1R 右前
2L 左前
2R 左后
