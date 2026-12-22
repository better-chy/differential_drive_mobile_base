# person_follower 设计说明

面向 **四轮差速底盘（`chassis_driver`）+ Orbbec Gemini 305 + Jetson AGX Xavier（Ubuntu 20.04 / ROS 2 Foxy）** 的视觉自动寻人跟随模块。

## 1. 数据流与线程架构

```mermaid
flowchart LR
    Cam["Orbbec Gemini 305<br/>848x480 @ 30Hz<br/>depth_registration=true"] -->|RGB + Depth + CameraInfo| Sub["ROS 2 订阅回调<br/>仅缓存最新帧（零堆积）"]
    Sub -->|Event 唤醒| Vision["独立推理线程<br/>YOLO11 TRT + 外观锁人 + 深度融合"]
    Vision -->|TrackUpdate| Timer["20 Hz 固定控制定时器<br/>FollowController + 看门狗保活"]
    Timer -->|/cmd_vel 20Hz| Chs["chassis_driver"]
    Timer -.->|异步重试 /chassis/enable| Chs
    Chs -.->|/chassis/status| Timer
    Vision -.->|按需绘制| Debug["/person_follower/debug_image"]
```

关键工程决策：
1. **推理线程与控制定时器解耦**：YOLO11 推理在独立线程只处理**最新一帧**（不积压延迟）；`/cmd_vel` 由独立 20 Hz 定时器持续发送，稳定喂给 `chassis_driver` 的 `0.25 s` 看门狗。
2. **零 `cv_bridge` 依赖**：直接用 `numpy.frombuffer` 解包 `sensor_msgs/Image`（兼容 `rgb8`/`bgr8`/`16UC1`/`32FC1`），避免 Jetson Ubuntu 20.04 上 OpenCV / Boost / NumPy ABI 冲突。
3. **零 PyTorch/PyCUDA 依赖推理**：`detector.py` 的 `tensorrt` 后端直接调用 JetPack 5.1 自带的 `python3-libnvinfer` + `ctypes` 绑定 `libcudart.so`，只需在 PC 上把 `yolo11n.pt` 导出为静态 ONNX（opset 13），拷到 Jetson 用 `trtexec` 编成 `.engine` 即可原生跑 FP16 TensorRT。同时也兼容 `ultralytics` / `onnxruntime` / `opencv_dnn`。
   - **libcudart 加载顺序有讲究**：`_CudaRuntime` 按
     `/usr/local/cuda-11.4/targets/aarch64-linux/lib/libcudart.so.11.0` → `libcudart.so.11.0`
     → `libcudart.so` → `libcudart.so.12` 依次尝试，**CUDA 11.4 的绝对路径必须排第一**。
     原因：TensorRT 8.5 是 cuda11.4 版本，若系统同时装了 CUDA 12.x，裸名 `libcudart.so`
     会命中 12.x，与 11.4 编译的引擎不兼容，报 `CUDA runtime error 3 in cudaStreamCreate`。

## 2. Gemini 305 短基线测距融合

Orbbec Gemini 305 基线为 **18 mm**（最佳深度 7–50 cm，标称 4–100 cm+）。针对跟人行走常见的 0.7–3.0 m 距离：

1. **躯干核心 ROI 深度**：取人物检测框中央 `x ∈ [25%, 75%]`、`y ∈ [20%, 60%]` 区域，过滤无效值并取 **35 分位数**（天然剔除从人物边缘漏入的远处背景像素）。
2. **在线单目比例尺自标定**：当锁定目标处于 Gemini 305 深度可靠区间（`0.45–1.55 m`）且检测框未被画面上下边界裁切时，在线平滑标定该人专属的表观身高/肩宽比例 $H_{\text{cal}} = Z_{\text{depth}} \cdot h_{\text{bbox}} / f_y$。
3. **超距/空洞平滑降级**：人走到 2 m 外或室外强光/黑色衣物导致深度空洞时，自动用在线标定后的单目框高（或未裁切时的肩宽）估距，再经 EMA 滤波输出，避免距离跳变。
4. **前方中央防撞条带**：每帧检查深度图中央近区，若任意物体近于 `front_obstacle_stop_distance_m`（默认 0.50 m），立刻封锁前进速度。

## 3. 目标锁定与抗路人干扰状态机

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> SEARCHING: enable(true)
    SEARCHING --> LOCKED: 正前方候选连续命中 N 帧
    LOCKED --> LOST_COASTING: 目标丢帧
    LOST_COASTING --> LOCKED: 预测框/外貌重新匹配
    LOST_COASTING --> REACQUIRE: 超过 lost_coast_timeout_s
    REACQUIRE --> LOCKED: 原目标外貌连续 2 帧重识别
    LOCKED --> SEARCHING: /person_follower/relock
    REACQUIRE --> SEARCHING: /person_follower/relock
    SEARCHING --> IDLE: enable(false)
    LOCKED --> IDLE: enable(false)
    LOST_COASTING --> IDLE: enable(false)
    REACQUIRE --> IDLE: enable(false)
```

- **锁定条件**：只锁车体正前方 `0.65–2.80 m`、水平偏角 `±22°` 内最近的人，连续确认 5 帧才锁定。
- **防跟歪设计**：
  - 帧间匹配融合运动预测框 IoU + 中心距 + 尺寸一致性 + 上下身 HSV 颜色直方图（Bhattacharyya 相似度）；
  - 当有路人框与主人框重叠（`IoU >= 0.15`）时**暂停更新外貌模板**，避免模板漂移到路人身上；
  - 进入 `REACQUIRE` 后车体完全停住，只等待**原目标外貌重入画面**或人工调用 `/person_follower/relock`，不会在快递站人多时随手锁一个陌生人跟走。

## 4. ROS 2 接口表

| 接口 | 名称 | 类型 | 说明 |
| --- | --- | --- | --- |
| 订阅 | `/camera/color/image_raw` | `sensor_msgs/Image` | Gemini 305 彩色图 |
| 订阅 | `/camera/depth/image_raw` | `sensor_msgs/Image` | Gemini 305 对齐深度图（`depth_registration:=true`） |
| 订阅 | `/camera/color/camera_info` | `sensor_msgs/CameraInfo` | 相机内参（未收到时按 94°×68° 兜底） |
| 订阅 | `/chassis/status`（可选） | `chassis_interfaces/ChassisStatus` | 监控底盘使能状态 |
| 发布 | `/cmd_vel` | `geometry_msgs/Twist` | 20 Hz 持续下发速度指令（REP-103：`+X` 前进、`+Z` 左转） |
| 发布 | `/person_follower/status` | `std_msgs/String` | 5 Hz JSON 运行状态 |
| 发布 | `/person_follower/debug_image` | `sensor_msgs/Image` | 仅在有订阅者时发布的叠加调试画面 |
| 客户端 | `/chassis/enable` | `std_srvs/SetBool` | 自动使能底盘（默认最多重试 3 次，间隔 1 s） |
| 服务 | `/person_follower/enable` | `std_srvs/SetBool` | 启停视觉寻人跟随 |
| 服务 | `/person_follower/relock` | `std_srvs/Trigger` | 清除当前锁定人物，重新锁定正前方目标 |
