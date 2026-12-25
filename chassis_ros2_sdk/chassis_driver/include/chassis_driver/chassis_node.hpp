#ifndef CHASSIS_DRIVER__CHASSIS_NODE_HPP_
#define CHASSIS_DRIVER__CHASSIS_NODE_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#include "chassis_interfaces/msg/chassis_status.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include "chassis_driver/usb_can_a.hpp"

namespace chassis_driver
{

/// 底盘驱动节点：/cmd_vel -> CAN2 0x310，CAN2 上行数据 -> /odom、/imu/data、/chassis/status。
class ChassisNode : public rclcpp::Node
{
public:
  ChassisNode();
  ~ChassisNode() override;

private:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  void onCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg);
  void onEnable(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response);
  void onResetOdom(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  void tick();
  void handleFrame(const CanFrame & frame);
  void updateOdometry(TimePoint now, double dt);
  void publishImu();
  void publishStatus();

  uint8_t sendCommand(uint8_t opcode, int16_t left, int16_t right);
  bool requestStatus(uint8_t opcode, double timeout, uint8_t & state);
  bool disarm(bool wait);
  bool imuFresh() const;
  double secondsSince(TimePoint point) const;
  static const char * statusText(uint8_t state);

  std::unique_ptr<UsbCanA> link_;

  // 参数
  double wheel_radius_{0.0825};
  double track_width_{0.45};
  bool swap_sides_{false};
  double session_rpm_{10.0};
  double max_rpm_{10.0};
  double max_linear_{0.08};
  double max_angular_{0.6};
  double cmd_timeout_{0.25};
  double status_timeout_{0.5};
  double telemetry_timeout_{0.35};
  double control_period_{0.05};
  bool publish_odom_tf_{true};
  bool publish_joint_states_{true};
  std::string odom_source_;
  std::string odom_frame_;
  std::string base_frame_;
  std::string imu_frame_;

  // 链路与会话状态
  bool armed_{false};
  uint16_t session_{0};
  uint8_t sequence_{0};
  uint8_t stm32_state_{0};
  bool status_seen_{false};
  TimePoint last_status_{};
  bool link_fault_logged_{false};
  bool cmd_seen_{false};
  TimePoint last_cmd_{};
  int16_t target_left_{0};
  int16_t target_right_{0};
  uint8_t control_source_{0};
  std::string detail_;

  // 上行遥测
  int16_t wheel_tenths_[4]{0, 0, 0, 0};
  int16_t wheel_current_[4]{0, 0, 0, 0};
  uint8_t wheel_valid_{0};
  uint8_t current_valid_{0};
  TimePoint wheel_time_{};
  TimePoint current_time_{};
  int16_t imu_angle_[3]{0, 0, 0};
  int16_t imu_gyro_[3]{0, 0, 0};
  int16_t imu_accel_[3]{0, 0, 0};
  uint8_t imu_angle_ok_{0};
  uint8_t imu_gyro_ok_{0};
  uint8_t imu_accel_ok_{0};
  TimePoint imu_angle_time_{};
  TimePoint imu_gyro_time_{};
  TimePoint imu_accel_time_{};

  // 里程计
  double x_{0.0};
  double y_{0.0};
  double yaw_{0.0};
  double vx_{0.0};
  double wz_{0.0};
  double wheel_angle_[4]{0.0, 0.0, 0.0, 0.0};
  bool odom_valid_{false};
  TimePoint last_odom_time_{};

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<chassis_interfaces::msg::ChassisStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace chassis_driver

#endif  // CHASSIS_DRIVER__CHASSIS_NODE_HPP_
