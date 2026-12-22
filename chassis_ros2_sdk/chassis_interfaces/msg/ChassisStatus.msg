# 底盘状态汇总，供上层监控与异常处理使用。
# 轮子顺序固定为：0=左前(LF) 1=左后(LR) 2=右前(RF) 3=右后(RR)。
# 轮速与电流的符号为“车体前进方向为正”，由固件完成轮向映射后上传。

std_msgs/Header header

# 驱动节点自身所处的控制状态
uint8 CONTROL_IDLE=0            # 未使能，不下发速度
uint8 CONTROL_ROS=1             # 已使能，正在转发 /cmd_vel
uint8 CONTROL_WATCHDOG_STOP=2   # /cmd_vel 超时，已请求停车
uint8 CONTROL_LINK_LOST=3       # STM32 状态帧超时，已请求停车
uint8 CONTROL_STM32_FAULT=4     # STM32 上报非就绪状态，已请求停车
uint8 control_source

# STM32 通过 0x311 回报的状态码
uint8 STM32_STOPPED=0
uint8 STM32_READY=1
uint8 STM32_BUSY=2
uint8 STM32_REJECTED=3
uint8 STM32_FAULT=4
uint8 stm32_state

bool armed              # 驱动是否已取得控制权并使能
bool stm32_online       # 最近 status_timeout 内是否收到 0x311 状态帧
bool odom_valid         # 里程计数据是否新鲜可用
bool imu_online         # IMU 三组数据是否新鲜可用

uint8 wheel_valid_mask          # 位 0..3 对应四个轮子的轮速有效
int16[4] wheel_speed_tenths_rpm # 单位 0.1 RPM
uint8 current_valid_mask        # 位 0..3 对应四个轮子的电流有效
int16[4] wheel_current_tenths_amp # 单位 0.1 A

string detail            # 便于日志排查的文字说明
