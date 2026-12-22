# 调参指南（Tuning Guide）

本文回答一个问题：**想调某个行为，参数在哪里改、怎么生效、怎么验证。**

---

## 一、先记住三条铁律

1. **所有可调项都在一个文件里**：`person_follower/config/follower.yaml`
   Jetson 上的实际路径：`~/chassis_ws/src/person_follower/config/follower.yaml`
2. **改完必须重启节点才生效**。`follower_node.py` 在 `__init__` 里用
   `declare_parameter(...).value` 一次性读入并缓存成成员变量，**没有注册
   `on_set_parameters_callback`**，所以运行中执行 `ros2 param set` 只会改 ROS
   参数服务器上的值，节点内部逻辑不会跟着变。想不重启临时试，只能改 YAML 再重启。
3. **改 YAML 之后要确认用的是哪份文件**。launch 默认加载
   `install/person_follower/share/person_follower/config/follower.yaml`。
   - 若是 `--symlink-install` 且 src 的 config 已被符号链接，改 src 即可；
   - 否则必须重新 `colcon build --packages-select person_follower`。
   稳妥做法：改完 src → `colcon build` → 重启节点。

---

## 二、速度到底由谁决定：三层闸门

小车最终速度 = **三层限速里最严的那一层**。只改 YAML 常常"没反应"，原因就在这里。

```
follower.yaml          FollowController            chassis_driver          STM32 固件
max_linear_speed  →   kp·err + 斜率限幅      →   节点内限幅/看门狗   →   CAN2 转速上限
   0.60 m/s            实际输出更小              可能更小               10 RPM ≈ 0.086 m/s
   ↑ 你能直接改         ↑ 也在 YAML 里             ↑ chassis.yaml        ↑ 需要刷固件
```

**当前最严的是固件**：STM32 默认 CAN2 限速 10 RPM ≈ 0.086 m/s（比人慢走还慢）。
所以台架阶段即使 `max_linear_speed: 0.60`，车也只会龟速。户外实机跟人之前，
必须先放开固件限速并同步 `chassis_driver` 的 `chassis.yaml`。

---

## 三、按"你想改什么"查参数

### 1. 跟车距离与停止行为

| 现象 / 需求 | 参数 | 当前值 | 调法 |
|---|---|---|---|
| 想让车离人更远一点 | `target_distance_m` | 1.25 | 调大 → 保持更远；调小 → 贴得更近 |
| 车在目标距离附近反复顿挫 | `distance_deadband_m` | 0.15 | 调大 → 更稳不抖；调小 → 跟得更紧 |
| 人走近到多少才停 | `stop_distance_m` | 0.70 | 必须 **小于** `target_distance_m`，否则永远进不了"保持距离"区 |
| 人贴太近想让它后退 | `allow_reverse` | false | 设为 true（**无后视传感器，户外建议保持 false**） |
| 倒车触发距离 | `reverse_trigger_distance_m` | 0.50 | 配合 `allow_reverse` 使用 |

### 2. 速度手感（快慢 / 顿挫 / 甩尾）

| 现象 / 需求 | 参数 | 当前值 | 调法 |
|---|---|---|---|
| 整体最高前进速度 | `max_linear_speed` | 0.60 | 单位 m/s，受固件与底盘限幅二次约束 |
| 最高倒车速度 | `max_reverse_speed` | 0.15 | 只在 `allow_reverse: true` 时有意义 |
| 最高转向速度 | `max_angular_speed` | 0.80 | rad/s |
| 起步太猛 / 想更平顺 | `max_linear_accel` | 0.45 | 调小 → 更柔和；调大 → 起步更窜 |
| 刹车太软 / 刹不住 | `max_linear_decel` | 1.00 | 调大 → 减速更快（安全停止时还会自动 ×2.5） |
| 转向抖 / 转向过猛 | `max_angular_accel` | 1.50 | 调小 → 转向更缓 |
| 转大弯时甩尾 | `turn_slowdown_angle_deg` | 35 | 调小 → 偏角稍大就大幅减速，更保守 |

### 3. 跟随响应（PID）

| 现象 / 需求 | 参数 | 当前值 | 调法 |
|---|---|---|---|
| 距离远了反应太慢 | `kp_linear` | 0.65 | 调大 → 追上更快，过大则冲过头再回退 |
| 距离误差抖动 | `kd_linear` | 0.08 | 调大 → 抑制超调，过大则放大噪声 |
| 转向对准太慢 | `kp_angular` | 1.35 | 调大 → 对准更快，过大则左右摆 |
| 转向摆动 | `kd_angular` | 0.12 | 调大 → 阻尼更强 |
| 目标在正前方小幅偏一点就动 | `bearing_deadband_deg` | 4.0 | 调大 → 小偏角不动，更稳 |

### 4. 锁定 / 跟丢 / 重新找人

| 现象 / 需求 | 参数 | 当前值 | 调法 |
|---|---|---|---|
| 一开机就锁到路人 | `lock_max_bearing_deg` | 22 | 调小 → 只锁正前方更窄范围 |
| 锁太远的人 | `lock_max_distance_m` | 2.80 | 调小 |
| 站太近不让锁 | `lock_min_distance_m` | 0.65 | 调小 → 允许更近时锁定 |
| 误检一帧就锁定 | `lock_confirm_frames` | 5 | 调大 → 需要连续更多帧确认 |
| 人短暂被遮挡就跟丢 | `lost_coast_timeout_s` | 0.90 | 调大 → 丢失后多等一会儿 |
| 跟丢后想保留多久外貌模板 | `reacquire_timeout_s` | 15.0 | 调大 → 更久内不会去锁路人 |
| 跟丢后不想让它转头找 | `search_turn_on_loss` | true | 设为 false 原地停 |
| 转头找人的速度 | `search_turn_speed_rad_s` | 0.25 | 调小更温和 |
| 跟丢后重新锁到了别人 | `reacquire_appearance_threshold` | 0.58 | 调大 → 更严格（要求外观更像） |
| 外观（衣服颜色）权重 | `appearance_weight` | 0.45 | 0~1，调大更看重衣着颜色 |

### 5. 检测（认不出人 / 认错人）

| 现象 / 需求 | 参数 | 当前值 | 调法 |
|---|---|---|---|
| 人稍微远一点就检测不到 | `conf_threshold` | 0.40 | 调低（如 0.25）→ 更灵敏，误检增多 |
| 误检太多 | `conf_threshold` | 0.40 | 调高（如 0.55） |
| 小目标（远处/半身）被过滤 | `min_box_height_px` | 60 | 调小 |
| 检测框重叠被合并 | `nms_iou_threshold` | 0.45 | 调大 → 更不容易合并 |
| 想检测别的类别 | `target_class_ids` | [0] | COCO 中 0=person |
| 换模型 | `model_path` | `/home/jetson/models/yolo11n_fp16.engine` | 也可启动时 `model_path:=<路径>` 覆盖 |
| 强制推理后端 | `detector_backend` | auto | tensorrt / onnxruntime / ultralytics / opencv_dnn |

### 6. 测距与防撞

| 现象 / 需求 | 参数 | 当前值 | 调法 |
|---|---|---|---|
| 深度有效但被判为不可靠 | `max_reliable_depth_m` | 2.00 | 调大 → 更远仍信深度；调小 → 更早降级为单目框高估距 |
| 深度噪声大导致距离乱跳 | `max_depth_iqr_m` | 0.45 | 调小 → 更严格，抖动更少但更容易降级 |
| 深度有效像素比例门槛 | `min_depth_valid_ratio` | 0.15 | 调大 → 要求更多有效深度 |
| 距离数值滞后、反应慢 | `distance_ema_alpha` | 0.35 | 调大 → 响应快；调小 → 更平滑 |
| 方位角滞后 | `bearing_ema_alpha` | 0.40 | 同上 |
| 单目估距偏差大（你的身高不同） | `assumed_person_height_m` | 1.70 | 改成实际身高，估距更准 |
| 前方障碍刹停 | `enable_front_obstacle_stop` | true | 调试时可临时关 |
| 障碍多近算危险 | `front_obstacle_stop_distance_m` | 0.50 | 调大 → 更早停 |
| 障碍占画面比例门槛 | `front_obstacle_min_ratio` | 0.08 | 调大 → 要求更大面积才判障碍 |
| 图像断流多久自动刹停 | `image_timeout_s` | 0.5 | 秒 |

### 7. 控制频率与底盘对接

| 现象 / 需求 | 参数 | 当前值 | 说明 |
|---|---|---|---|
| `/cmd_vel` 发布频率 | `control_rate_hz` | 20.0 | **必须 ≥ 10 Hz**，否则 chassis_driver 0.25 s 看门狗会刹停 |
| 开机不自动跟随 | `start_enabled` | true | 设为 false 后需调 `/person_follower/enable` |
| 自动使能底盘 | `auto_enable_chassis` | true | 关闭后需手动调 `/chassis/enable` |
| 使能重试 | `chassis_enable_retries` / `chassis_enable_retry_interval_s` | 3 / 1.0 | 首次超时容错 |

### 8. 调试画面（影响性能，务必注意）

| 参数 | 当前值 | 说明 |
|---|---|---|
| `publish_debug_image` | true | 关掉可完全省掉渲染开销 |
| `debug_image_max_fps` | 5.0 | **只要 rviz2/rqt 订阅，逐帧全尺寸发布会把视觉 FPS 从 29 拖到 3~12** |
| `debug_image_scale` | 0.5 | 0.5 倍足够肉眼看；1.0 原尺寸 |

---

## 四、改参数的两种正规姿势

### 姿势 A：改 YAML（持久，推荐）

```bash
# 在 Jetson 上
nano ~/chassis_ws/src/person_follower/config/follower.yaml
cd ~/chassis_ws
source /opt/ros/foxy/setup.bash
colcon build --packages-select person_follower --symlink-install
# 然后 Ctrl+C 结束一键脚本，重新双击「一键测试 / 一键实机验证」
```

### 姿势 B：launch 参数覆盖（临时，不落盘）

`bringup_all.launch.py` 只暴露这几个：

```bash
ros2 launch person_follower bringup_all.launch.py \
  use_camera:=true \
  use_chassis:=false \
  follower_params:=/home/jetson/my_test.yaml \
  model_path:=/home/jetson/models/yolo11n_fp16.engine \
  serial_port:=/dev/chassis_can
```

想临时试一组参数：复制一份 `follower.yaml` 改成 `my_test.yaml`，用
`follower_params:=` 指过去，这样不用动主线配置。

### ❌ 不要指望 `ros2 param set`

```bash
ros2 param set /person_follower_node max_linear_speed 0.3   # 无效！
```

它会把参数服务器的值改掉，但节点内部早就把 0.60 缓存进了 `FollowController`，
控制逻辑不会变。**唯一例外**是没有任何一个参数做运行时回调——目前全部如此。

---

## 五、调完怎么验证

### 1. 每秒一行关键字段（最快）

用桌面上的「一键测试」脚本，终端会自动每秒打印一行：

```
[12:00:01] LOCKED  #1  0.44/depth  +27.1  +0.00  +0.32  YES  OK  32.1  --  front obstacle stop  4x/s
```

| 列 | 含义 |
|---|---|
| `LOCKED` | 状态：SEARCHING / LOCKED / LOST_COASTING / REACQUIRE / IDLE |
| `#1` | 锁定目标的 track id |
| `0.44/depth` | 距离（米）/ 距离来源（depth 或 mono） |
| `+27.1` | 方位角（度），左正右负 |
| `+0.00` | `linear_x`（m/s） |
| `+0.32` | `angular_z`（rad/s），左正右负 |
| `YES` | 是否检测到前方障碍过近 |
| `OK` | 图像新鲜度（`STALE` 表示图像断流已刹停） |
| `32.1` | 视觉 FPS |
| `--` | 底盘是否在线 |
| `front obstacle stop` | 控制器给出的原因（`reason`），调参时看这一列最有用 |

### 2. 完整 JSON

```bash
ros2 topic echo --full-length /person_follower/status
```

不加 `--full-length` 会被截断（你之前看到的 `"obstacle_too_close": t...` 就是这个原因）。

### 3. 看画面

- 双击「一键测试」会自动开 rviz2 并订阅 `/person_follower/debug_image`（QoS 已是 Best Effort）
- 或 `ros2 run rqt_image_view rqt_image_view`（不在 PATH，必须用 `ros2 run`）
- **如果画面一开视觉 FPS 就掉**：检查 `debug_image_max_fps` / `debug_image_scale`

### 4. 常用诊断命令

```bash
ros2 topic hz /person_follower/status            # 状态发布频率
ros2 topic hz /camera/color/image_raw            # 相机帧率
ros2 topic info /person_follower/debug_image -v  # 订阅者与 QoS
ros2 param list /person_follower_node            # 节点实际参数值
ros2 param dump /person_follower_node            # 导出全部当前值（确认改动是否生效）
ros2 node list                                   # 节点是否在线
```

### 5. 单元测试（改完先跑一遍）

```bash
cd ~/chassis_ws
source /opt/ros/foxy/setup.bash
python3 -m pytest src/person_follower/test -q
```

控制器 / 跟踪器 / 测距的逻辑都在测试覆盖内，改 `controller.py`、
`tracker.py`、`distance.py` 后务必跑一次。

---

## 六、常见症状速查

| 症状 | 先看这里 |
|---|---|
| 车完全不动 | `use_chassis` 是否 true；`/chassis/enable` 是否成功；`reason` 列；固件限速 |
| 车很慢很慢 | STM32 固件 10 RPM 限速 + chassis.yaml 限幅 |
| 一直 `SEARCHING` 锁不上 | `lock_min/max_distance_m`、`lock_max_bearing_deg`、`conf_threshold`、`min_box_height_px` |
| 锁定后距离乱跳 | `max_depth_iqr_m`、`min_depth_valid_ratio`、`distance_ema_alpha` |
| 距离来源总是 `mono` | `max_reliable_depth_m` 太小，或深度图有效率低 |
| 一开 rviz 就卡顿 | `debug_image_max_fps`、`debug_image_scale`、`publish_debug_image` |
| 走快了跟不上 | `kp_linear`、`max_linear_speed`、`max_linear_accel`（并先确认固件限速） |
| 左右摆动 | `kp_angular` 调小 / `kd_angular` 调大 / `bearing_deadband_deg` 调大 |
| 走走停停顿挫 | `distance_deadband_m` 调大 / `max_linear_accel` 调小 |
| 时不时刹停 | `front_obstacle_stop_distance_m`、`front_obstacle_min_ratio`、`image_timeout_s` |

---

## 七、代码位置对照（想改算法而不只是参数）

| 目录 / 文件 | 负责什么 |
|---|---|
| `person_follower/config/follower.yaml` | **所有参数** |
| `person_follower/person_follower/follower_node.py` | 节点装配：读参数、订阅相机、调度视觉线程与控制定时器、发布 status/debug |
| `person_follower/person_follower/controller.py` | 差速 PD 控制 + 斜率限幅 + 安全刹停（速度手感逻辑都在这） |
| `person_follower/person_follower/tracker.py` | 锁定、防跟丢、外观模板重识别 |
| `person_follower/person_follower/distance.py` | 深度/单目融合估距、方位角、障碍检测 |
| `person_follower/person_follower/detector.py` | YOLO 推理后端（TensorRT/ONNX/Ultralytics/OpenCV DNN） |
| `person_follower/person_follower/visualizer.py` | 调试画面叠加框与文字 |
| `person_follower/launch/bringup_all.launch.py` | 一键拉起 相机 + 底盘 + 跟随节点 |
| `person_follower/launch/follower.launch.py` | 只拉起跟随节点 |
| `scripts/follow_test.sh` | Jetson 桌面一键测试脚本（test / real / monitor） |
| `scripts/build_trt_engine_jetson.sh` | 编译 TensorRT FP16 引擎 |
| `scripts/export_yolo11_onnx.py` | Windows 侧导出 ONNX |
| `scripts/install_orbbec_ros2_foxy.sh` | 安装 OrbbecSDK_ROS2 |

---

## 八、推荐调参顺序

1. **先不动任何参数**，用「一键测试」（`use_chassis:=false`）确认：
   `state=LOCKED`、`distance_source=depth`、距离数值合理、视觉 FPS ≥ 25。
2. 站到不同距离，看 `linear_x` 是否符合预期：
   `< 0.70 m → 0`；`1.10~1.40 m → 0`（死区）；`> 1.40 m → 正值`。
3. 左右走动，看 `bearing_deg` / `angular_z` 是否左正右负、是否摆动。
4. 手在相机前 0.5 m 内晃，确认 `obstacle_too_close=YES` 且 `linear_x=0`。
5. 上述都对了，再开「一键实机验证」；**先在空旷场地**，并先处理固件限速。
6. 每次只改 **一个** 参数，改完重启、跑一遍上面的检查，记录结果。
