# STM32 四轮差速底盘控制

STM32F407 驱动四个固定轮毂电机，通过左右轮组的速度差转向。Windows 上的 Python Qt 工具提供方向按钮、速度设置和状态回报。开发和排故时，也可以直接用串口助手查询驱动器、单独点动任意一路，或同时测试多路电机。

## 实物照片

<!-- 将照片放进 Doc/images/ 后取消下面一行的注释，并按实际文件名修改链接。 -->
<!-- ![四轮差速底盘实物](Doc/images/chassis.jpg) -->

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

前进、后退时左右两侧同速，左转时左侧半速，右转时右侧半速。每路电机的实际正向由固件中的 `forward_sign` 决定。调换相同节点下的两个通道时，按实物接线重新确认轮向。 [底盘控制与轮向配置](User/MOTOR_ZLAC8015D/ZLAC8015D_Console.c)

## 编译与烧录

1. 使用 Keil MDK 5 打开 [Project.uvprojx](Project/RVMDK（uv5）/Project.uvprojx)，选择 `BH_F407` 目标。工程配置使用 ARM Compiler 5.06，设备为 `STM32F407ZGTx`。
2. 执行 **Build**，固件文件生成在 `Output/Project.hex`。如果工具要求输出目录，在仓库根目录新建 `Output` 和 `Listing`。
3. 按板子的调试器配置烧录。首次通电测试时将四轮架空，先用 `STA` 确认两台驱动器应答、故障码为零，再用 `JOG` 逐轮核对前进方向。 [轮向标定与试车](Tools/ChassisControl/README.md)

## 操作底盘

### Qt 上位机

在仓库根目录运行以下命令。安装依赖后，也可以双击上位机目录下的 [run.cmd](Tools/ChassisControl/run.cmd)。

```powershell
python -m pip install -r Tools/ChassisControl/requirements.txt
python Tools/ChassisControl/chassis_control.py
```

选择连接到 UART4 的 COM 口。按住方向按钮移动，松开按钮或切出窗口时发送停车命令。走直线时，界面上的速度对应两侧目标轮速。转弯时，它对应外侧目标轮速。

### 串口调试

使用 `115200、8N1`，每条命令以回车或换行结束。Qt 界面和串口助手切换使用时，先释放串口。

| 示例 | 作用 |
| --- | --- |
| `STA` | 在停车后查询两台驱动器的状态、故障码和实际转速 |
| `STP` | 向两台驱动器发停车命令并查询确认 |
| `JOG 1L 5 0.5` | 按正向 5 RPM 点动 `1L` 0.5 秒 |
| `JOG 1L 5 0.5 2R -5 1` | 两路分别按各自的转向、转速和时长点动 |
| `MOV LEFT 6` | 左侧目标 3 RPM、右侧目标 6 RPM，执行差速左转 |

整车动作可选 `FWD`、`REV`、`LEFT`、`RIGHT`。收到 `MOV OK` 后，Qt 每 100 毫秒发送一次 `KEEP`。STM32 连续 500 毫秒未收到保活时会下发停车。`JOG` 与整车动作互斥，各点动通道独立计时。 [可复制的单轮和多轮命令](Doc/串口电机调试命令.md)

## 工程目录

| 路径 | 内容 |
| --- | --- |
| [User/MOTOR_ZLAC8015D](User/MOTOR_ZLAC8015D) | CANopen 电机驱动、底盘差速和串口命令 |
| [Bsp](Bsp) | CAN、UART、定时器等板级外设驱动 |
| [Libraries](Libraries) | CMSIS 和 STM32F4 标准外设库 |
| [Project](Project) | Keil 工程及目标配置 |
| [Tools/ChassisControl](Tools/ChassisControl) | Python Qt 串口上位机 |
| [Doc](Doc) · [tests](tests) | 调试说明与主机侧测试 |

默认 Keil 目标运行串口底盘控制。JY901P 带有独立诊断入口，启用方式见固件的条件编译配置。ELRS/SBUS 遥控输入仍待接入。 [固件入口](User/main.c)

原工程也保留了 [ReadMe.txt](ReadMe.txt)，使用 GB 2312 重新打开即可阅读旧说明。第三方代码沿用各文件中的原版权和许可声明。
