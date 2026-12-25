> 整体总览请先看 [仓库总 README](../README.md)，手机热点网页入口见 [jetson_chassis_web/README.md](../jetson_chassis_web/README.md)，当前生效限速以 [LIMITS.md](../jetson_chassis_web/LIMITS.md) 为准。本文保留桌面原工程部署及历史调试记录。

# person_follower_ros2

四轮差速底盘的 **视觉自动寻人跟随** ROS 2 Foxy 独立功能包（**Orbbec Gemini 305 + YOLO11 TensorRT + `chassis_driver`**，面向 Jetson AGX Xavier / Ubuntu 20.04 / L4T R35.7.0）。

> 架构与算法细节见 [`docs/DESIGN.md`](docs/DESIGN.md)。
> 调速度 / 调参数 / 排查症状见 [`docs/TUNING.md`](docs/TUNING.md)。

## 目录结构

```text
person_follower_ros2/
├── README.md                            # 本部署与调试手册
├── docs/DESIGN.md                       # 系统架构、Gemini 305 测距融合与锁人状态机说明
├── docs/TUNING.md                       # 调参指南：参数在哪改、怎么生效、怎么验证、症状速查
├── scripts/
│   ├── install_orbbec_ros2_foxy.sh      # Jetson 一键安装 OrbbecSDK_ROS2 (v2-main) + udev
│   ├── export_yolo11_onnx.py            # 在 Windows PC 导出 yolo11n.pt -> yolo11n.onnx (opset 13)
│   ├── build_trt_engine_jetson.sh       # 在 Jetson 用 trtexec 编为 FP16 TensorRT 引擎
│   ├── follow_test.sh                   # 一键测试/实机验证：启动节点 + rviz2 + 每秒一行状态
│   ├── follow_test_*.desktop            # 桌面图标（一键测试 / 一键实机验证 / 只监控和画面）
│   └── install_desktop_icons.sh         # 部署图标并补 metadata::trusted（否则双击会打开文本编辑器）
├── yolo11n.onnx                         # 步骤 1 导出产物（10.2 MB，需拷到 Jetson ~/models/；不入 Git，按步骤 1 生成）
├── yolo11n.pt                           # Ultralytics 自动下载的权重，仅 Windows 导出时用，Jetson 不需要（不入 Git）
└── person_follower/                     # ROS 2 Foxy 功能包（拷贝到 ~/chassis_ws/src/）
    ├── config/follower.yaml             # 全量可调参数
    ├── launch/follower.launch.py        # 单独启动寻人节点
    ├── launch/bringup_all.launch.py     # 一键拉起 Gemini 305 + chassis_driver + person_follower
    ├── person_follower/                 # 检测 / 外观 / 测距融合 / 锁人跟踪 / 差速控制 / ROS 节点
    └── test/                            # 离线单元测试
```

---

## 一、为什么用 YOLO11n + 纯 TensorRT 8.5

- **模型选型**：`yolo11n` 相比 `yolov8n` 参数量更小、精度更高，且 ONNX 输出张量结构完全一致，后续如果你自己训练了「人体背部」专用 YOLO11 模型，直接替换 `model_path` 即可零改动接入。
- **避开 Jetson Python 3.8 依赖坑**：本包自带基于 JetPack 原生 `tensorrt` + `libcudart` 的推理后端，**不需要在 Jetson 上折腾 PyTorch / Torchvision / Ultralytics 轮子**——只需在 Windows 电脑导出 `yolo11n.onnx`，拷到 Jetson 上用 `trtexec` 一条命令编成 `yolo11n_fp16.engine`，即可在 AGX Xavier 上跑到 30+ FPS。

> ⚠️ **`trtexec` 并非 JetPack 默认自带**。它由 `libnvinfer-bin` 包提供，部分 Jetson 镜像未预装，
> 需 `sudo apt-get install -y libnvinfer-bin`（离线环境见步骤 2 的说明）。
> 注意 `nvidia-tensorrt` / `tensorrt-libs` 只是**元包，不含 `trtexec` 二进制**，装它们没用。

---

## 二、硬件安装建议（Orbbec Gemini 305）

1. **接口**：务必用原装 Type-C 数据线直连 Jetson 的 **USB 3.0** 口（不要接 USB 2.0 Hub）。
   - **带宽账**：848×480@30fps 下彩色（YUYV 16-bit）约 24 MB/s + 深度（16-bit）约 24 MB/s，
     合计约 **390 Mbps**。USB 2.0 理论 480 Mbps、实际可用仅 280–320 Mbps，**带不动两路**。
   - **用拓展坞也可以**（Jetson USB 口不够时的常见做法），但有三点必须满足：
     1. 相机插拓展坞上标 **10Gbps / USB 3.x** 的口，**不要插 USB 2.0 口**；
     2. 拓展坞连 Jetson 的**上行线本身必须是 USB 3.x**，且插在 Jetson 的 USB 3.0 口上——
        上行线一旦协商成 USB 2.0，**整个拓展坞连同相机一起降速**，插 10Gbps 口也没用；
     3. 相机线必须是**数据线**，不能是只供电的充电线。
   - **插好后务必验证速率**，关键是看相机挂在 `5000M` 还是 `480M`：
     ```bash
     lsusb -t        # 相机所在行应显示 5000M；显示 480M 说明被降速，需换口或换线
     ```
2. **高度与仰角（非常重要）**：
   - 底盘本身仅 16 cm 高，如果相机平装在车头，1.2 m 距离下主要拍到人的小腿/膝盖，人体检测框不完整且衣服特征少。
   - 建议用支架将 Gemini 305 抬高到 **离地 35–60 cm**，并给 **向上仰角 15°–20°**，让 1.2 m 处刚好覆盖人的上身与背部。
   - 若只能装在车头低位（约 20 cm），请给 **向上仰角 20°–25°**。

---

## 三、部署步骤

### 1. 在 Windows 电脑导出 YOLO11n ONNX

```powershell
# 1) 安装导出依赖（装到 Python 环境，与当前目录无关，任意目录执行均可）
pip install ultralytics onnx

# 2) 切到本项目根目录后再导出（注意：脚本在 scripts/ 下，不是 person_follower_ros2\scripts\）
cd .\person_follower_ros2
python scripts\export_yolo11_onnx.py --weights yolo11n.pt --imgsz 640 --opset 13 --output yolo11n.onnx
```

> **常见报错对照**：
> - `no such option: --weights` → 你把 `pip install` 和 `python ...` 两条命令粘成了一行，pip 把 `--weights` 当成了自己的参数。**两条命令必须分开执行**。
> - `can't open file '...\person_follower_ros2\person_follower_ros2\scripts\...' [Errno 2]` → 你已经在 `person_follower_ros2` 目录里了，却又写了 `person_follower_ros2\scripts\...`，路径重复了一层。此时应写 `scripts\export_yolo11_onnx.py`。
> - `yolo11n.pt` 不存在没关系，Ultralytics 会自动下载到当前目录。

将 `yolo11n.onnx` 拷贝到 Jetson 的 `~/models/yolo11n.onnx`（以及整个 `person_follower_ros2` 目录）。

### 2. 在 Jetson 上编译 FP16 TensorRT 引擎

```bash
# 切到最大性能模式（可选，编译与运行时更快）
sudo nvpmodel -m 0 && sudo jetson_clocks

# 编译 yolo11n_fp16.engine
chmod +x ~/person_follower_ros2/scripts/build_trt_engine_jetson.sh
~/person_follower_ros2/scripts/build_trt_engine_jetson.sh ~/models/yolo11n.onnx ~/models/yolo11n_fp16.engine
```

编译成功的标志：脚本末尾打印 `=== Build complete: ... ===`，且 `trtexec` 无 `FAILED`。
产物约 7 MB（FP16）。

#### 2.1 编译前自检（重要，别跳过）

TensorRT 8.5 依赖 **CUDA 11.4** 运行时。**不少 Jetson 镜像只装了 CUDA 12.x，
而 TensorRT 仍是 cuda11.4 版本**——这种情况下编译和后续推理都会失败。逐项检查：

```bash
# 1) trtexec 是否存在（JetPack 未必自带，见下方排障表）
ls -la /usr/src/tensorrt/bin/trtexec

# 2) CUDA 11.4 运行时库是否齐全
ldconfig -p | grep -E 'libcudart.so.11|libcudla.so.1'

# 3) TensorRT Python 绑定能否导入
python3 -c 'import tensorrt; print(tensorrt.__version__)'
```

#### 2.2 常见报错与修复

| 现象 | 根因 | 处理 |
|---|---|---|
| `ERROR: trtexec not found` | `trtexec` 由 `libnvinfer-bin` 提供，非默认安装 | `sudo apt-get install -y libnvinfer-bin`（**注意**：`nvidia-tensorrt` / `tensorrt-libs` 只是元包，不含二进制，装它们没用） |
| `error while loading shared libraries: libcudart.so.11.0` | 系统只有 CUDA 12.x，缺 11.4 运行时 | `sudo apt-get install -y cuda-cudart-11-4` |
| `error while loading shared libraries: libnvcudla.so` | 缺 CUDA 11.4 的 DLA 库 | `sudo apt-get install -y cuda-compat-11-4` |
| `undefined symbol: cudlaDrvSetTaskTimeoutInMs` | `libcudla.so.1` 被解析到了 12.x 版本 | `sudo apt-get install -y libcudla-11-4` |
| 装完仍报找不到 11.4 的库 | `/etc/ld.so.conf.d/000_cuda.conf` 排序在前，12.x 抢占优先级 | 新建 `/etc/ld.so.conf.d/000_cuda-11-4.conf`（**前缀 `000_` 才能抢在前面**）写入 `/usr/local/cuda-11.4/targets/aarch64-linux/lib` 和 `/usr/local/cuda-11.4/compat`，然后 `sudo ldconfig` |
| 引擎编好了，但 `detector.py` 报 `CUDA runtime error 3 in cudaStreamCreate` | `_CudaRuntime` 按 `libcudart.so` → `libcudart.so.11.0` 顺序加载，首项即命中 12.x | 本仓库 `detector.py` 已把 11.4 绝对路径置于候选首位；若你改过该逻辑请恢复 |

验证全部修复完成（**无需设置任何环境变量**）：

```bash
/usr/src/tensorrt/bin/trtexec 2>&1 | tail -3     # 应输出 &&&& PASSED
```

#### 2.3 Jetson 无外网时

`apt-get update` 在无默认路由 / DNS 解析失败时会直接报错。做法是**在有网的电脑上下载 deb，
传到 Jetson 后 `sudo dpkg -i *.deb`**：

```bash
# 在 Jetson 上列出缺失包并取下载地址
apt-get install -s -y libnvinfer-bin cuda-cudart-11-4 cuda-compat-11-4 libcudla-11-4
apt-get download --print-uris <包名>          # 拿到 URL，在有网电脑上逐个下载

# 传到 Jetson 后安装
sudo dpkg -i *.deb
sudo ldconfig
```

> 校验建议：每个 deb 传完后 `sha256sum` 对一遍。文件较大时（`cuda-compat-11-4` 约 14 MB）
> 注意分块传输，避免被单条命令长度限制截断。

### 3. 在 Jetson 上安装 Orbbec Gemini 305 ROS 2 驱动（SDK v2）

> Gemini 305 必须用 `OrbbecSDK_ROS2` 的 **`v2-main`** 分支，老版 v1 不支持。
> v2-main 已内含 **arm64 预编译 SDK**，无需 git 子模块，离线部署可直接用 tarball。

```bash
chmod +x ~/person_follower_ros2/scripts/install_orbbec_ros2_foxy.sh
~/person_follower_ros2/scripts/install_orbbec_ros2_foxy.sh ~/chassis_ws
```

**Jetson 无外网时的离线做法**（网线直连 PC、无默认路由的场景）：

1. 在有网的电脑上下载依赖 deb 与仓库 tarball：

```powershell
# 仓库（v2-main，含 arm64 预编译 SDK）
curl -L -o orbbec_arm64.tar.gz https://codeload.github.com/orbbec/OrbbecSDK_ROS2/tar.gz/refs/heads/v2-main

# 依赖 deb：在 Jetson 上用 apt-get install -s 列出缺失包，
# 再用 apt-get download --print-uris <包名> 取地址，在 PC 上逐个下载
```

2. 传到 Jetson 后，用预置 tarball 运行（脚本会自动跳过 git clone）：

```bash
ORBBEC_SRC_TARBALL=/tmp/orbbec_arm64.tar.gz \
  ~/person_follower_ros2/scripts/install_orbbec_ros2_foxy.sh ~/chassis_ws
```

> 脚本的 `apt-get update` / `apt-get install` 已改为允许失败（离线时会打印 WARN 但不中断），
> 缺失的 deb 请提前用 `sudo dpkg -i *.deb` 装好。

安装完成后**重新插拔 Gemini 305**，单独测试相机出图：

```bash
source ~/chassis_ws/install/setup.bash
ros2 launch orbbec_camera gemini_301_series.launch.py \
  depth_registration:=true \
  color_width:=848 color_height:=480 color_fps:=30 \
  depth_width:=848 depth_height:=480 depth_fps:=30

# 另一终端确认话题有数据
ros2 topic hz /camera/color/image_raw
ros2 topic hz /camera/depth/image_raw
```

> **实测参考值**（Gemini 305，848×480@30，USB3.2 / 5000M）：彩色 `rgb8` 约 **28.9 fps**、
> 深度 `16UC1` 约 **29.4 fps**，设备初始化约 2.8–3.8 s。
>
> ⚠️ `ros2 topic hz` 的输出经 **SSH 管道 + `timeout`** 时会被缓冲吞掉（什么都不打印）。
> 远程验证建议改用 Python 订阅计数，或在 Jetson 本地终端直接跑 `ros2 topic hz`。

### 4. 编译 `person_follower` 功能包

将 `person_follower_ros2/person_follower` 拷入 `~/chassis_ws/src/`（与 `chassis_interfaces`、`chassis_driver` 同级）：

```bash
cp -r ~/person_follower_ros2/person_follower ~/chassis_ws/src/
cd ~/chassis_ws
source /opt/ros/foxy/setup.bash
colcon build --packages-select person_follower --symlink-install
source install/setup.bash
```

检查 `~/chassis_ws/src/person_follower/config/follower.yaml` 中的 `model_path` 是否指向你实际的引擎路径（例如 `/home/<你的用户名>/models/yolo11n_fp16.engine`）。

> **注意用户名**：本仓库默认按 Jetson 用户名 `jetson` 配置（`follower.yaml` 与
> `follower_node.py` 的默认值均为 `/home/jetson/models/yolo11n_fp16.engine`）。
> 若你的用户名不是 `jetson`，**这两处都要改**——只改 yaml 的话，不带参数启动节点时
> 仍会回落到代码里的默认值而找不到引擎。

---

## 四、实机验证流程（按顺序做，安全第一）

### 一键脚本（推荐，Jetson 桌面双击即用）

Jetson 桌面上已放好 `follow_test.sh` 和三个桌面图标（`一键测试` / `一键实机验证` / `只监控和画面`）。
它会自动完成：启动节点 → 打开预配置好的 rviz2（显示 `/person_follower/debug_image`）→ 当前终端**每秒一行**打印关键字段。

```bash
~/Desktop/follow_test.sh            # 交互选模式
~/Desktop/follow_test.sh test       # 测试模式：不启动底盘，小车不会动
~/Desktop/follow_test.sh real       # 实机验证：启动 chassis_driver，小车会真的动（有 5 秒倒计时）
~/Desktop/follow_test.sh monitor    # 节点已在运行时：只开 rviz2 + 打印状态
```

每行输出形如（只保留关键字段，终端不再被 JSON 刷屏截断）：

```
[12:00:01] LOCKED  #1  0.44/depth  +27.1  +0.00  +0.32  YES  OK  32.1  --  front obstacle stop  4x/s
```

字段依次为：时间、状态、锁定 ID、距离(m)/来源、方位(deg)、v(m/s)、w(rad/s)、障碍、图像新鲜度、视觉 FPS、底盘状态、控制原因、每秒状态条数。
`Ctrl+C` 一键退出，会按进程组把相机、跟随节点、rviz2、监控全部清理干净。

可选环境变量：`FOLLOW_WITH_RQT=1` 同时开 `rqt_image_view` 看大图；`FOLLOW_NO_RVIZ=1` 不开 rviz2。
日志在 `~/follow_test_logs/`（`bringup_*.log`、`rviz_*.log`）。

> **重要：调试画面必须限帧缩放。** 早期版本只要 rviz2/rqt 一订阅
> `/person_follower/debug_image`，逐帧渲染并发布 848×480 BGR（1.2 MB）就会把视觉线程
> 从 30 FPS 拖到 3 FPS，实机跟随会明显发顿。现已在 `config/follower.yaml` 加了
> `debug_image_max_fps: 5.0` 与 `debug_image_scale: 0.5`（实测开 rviz2 仍保持 26–32 FPS）。
> 需要全分辨率全帧率时再把 `scale` 调回 `1.0`、`max_fps` 调大，但实机验证不建议。

### 阶段 1：不开底盘，先验证相机 + 检测 + 锁人 + 测距

```bash
source ~/chassis_ws/install/setup.bash
ros2 launch person_follower bringup_all.launch.py \
  use_chassis:=false \
  model_path:=$HOME/models/yolo11n_fp16.engine
```

另一终端实时查看状态 JSON（确认 `vision_fps`、`distance_m`、`distance_source`、`bearing_deg`、`state`）：

```bash
ros2 topic echo --full-length /person_follower/status
```

> Foxy 的 `ros2 topic echo` 默认会截断长行，务必加 `--full-length`，否则看不到 `linear_x` 等尾部字段。
> 日常查看更推荐用上面的 `follow_test.sh`，它本身就是每秒一行的精简输出。

站到相机正前方 1.2 m 处约 0.5 秒：
- `state` 应从 `SEARCHING` → `LOCKED`；
- 左右走动时 `bearing_deg` 左正右负，`angular_z` 左正右负；
- 走近到 < 0.70 m 时 `linear_x` 变为 `0.0`；走远到 > 1.40 m 时 `linear_x` 变为正值；
- 接显示器或局域网电脑可用 `rqt_image_view` 查看 `/person_follower/debug_image` 叠加框。

### 阶段 2：架空四轮，联调 `chassis_driver`

```bash
source ~/chassis_ws/install/setup.bash
ros2 launch person_follower bringup_all.launch.py \
  model_path:=$HOME/models/yolo11n_fp16.engine
```

确认：
1. 节点自动调用 `/chassis/enable` 并使能成功；
2. 人在正前方 1.8 m 时四轮向前转；人移到左侧时右轮快于左轮（左转）；人走近到 < 0.70 m 或走出画面 > 0.9 s 后车轮平稳停转。

常用控制命令：

```bash
# 暂停跟随（立刻发 0 速）
ros2 service call /person_follower/enable std_srvs/srv/SetBool "{data: false}"

# 恢复跟随
ros2 service call /person_follower/enable std_srvs/srv/SetBool "{data: true}"

# 清除当前锁定人物，重新锁定正前方的人
ros2 service call /person_follower/relock std_srvs/srv/Trigger "{}"
```

### 阶段 3：户外去快递站提速配置（重要！）

当前 `chassis_ros2_sdk` 默认把 CAN2 限速压在 **10 RPM（约 0.086 m/s）**，仅适合台架测试，户外跟人正常行走（0.5–0.9 m/s）前需同步修改两处：

> 注：最新版固件和 `chassis.yaml` 已将 CAN2 上限提升至 **174 RPM（约 1.50 m/s）** 并支持使能自动协商，详见 [`../jetson_chassis_web/LIMITS.md`](../jetson_chassis_web/LIMITS.md)。下方保留早期 10 RPM 台架版提速步骤作参考。

1. **STM32 固件** `STM32_Code/User/MOTOR_ZLAC8015D/ZLAC8015D_Console.c`：
   ```c
   // 原值 100 (10 RPM ≈ 0.086 m/s) -> 先改为 600 (60 RPM ≈ 0.52 m/s)，熟练后可到 1000 (0.86 m/s)
   #define CAN2_MAX_TENTHS_RPM 600
   ```
   重新用 Keil 编译烧录。
2. **底盘驱动参数** `chassis_ros2_sdk/chassis_driver/config/chassis.yaml`：
   ```yaml
   max_rpm: 60.0
   max_linear_speed: 0.50
   max_angular_speed: 0.80
   ```
3. **寻人节点参数** `person_follower/config/follower.yaml`：
   按实测手感微调 `max_linear_speed`（如 `0.50`）、`target_distance_m`（如 `1.25`）和 `kp_angular`（如 `1.35`）。

---

## 五、后续切换为你自训的「人体背部」YOLO11 模型

如果你后续采集并训练了专属的「人体背部」YOLO11 模型（单类 `back_person`，class id = `0`）：

1. 用 `scripts/export_yolo11_onnx.py --weights your_back_yolo11n.pt` 导出 ONNX；
2. 在 Jetson 上用 `scripts/build_trt_engine_jetson.sh` 编为 `.engine`；
3. 在 `config/follower.yaml` 中修改 `model_path` 指向新 `.engine` 文件即可，其余锁人、测距、控制代码无需任何改动。
