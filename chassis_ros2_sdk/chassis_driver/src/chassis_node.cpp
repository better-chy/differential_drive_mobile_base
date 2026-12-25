#include "chassis_driver/chassis_node.hpp"

#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>
#include <string>

#include "chassis_driver/can_protocol.hpp"
#include "chassis_driver/kinematics.hpp"
#include "tf2/LinearMath/Quaternion.h"

namespace chassis_driver
{
namespace
{

// JY901P 原始计数到物理量的换算，与固件网页端显示保持一致。
constexpr double kDegPerCount = 180.0 / 32768.0;
constexpr double kDegPerSecondPerCount = 2000.0 / 32768.0;
constexpr double kGPerCount = 16.0 / 32768.0;
constexpr double kGravity = 9.80665;

// Unmarked 0x311 replies belong to legacy 10 RPM firmware.
constexpr double kLegacyRpm = 10.0;

const char * const kWheelJointNames[4] = {
  "wheel_fl_joint", "wheel_rl_joint", "wheel_fr_joint", "wheel_rr_joint"};

double clampValue(double value, double limit)
{
  return std::max(-limit, std::min(limit, value));
}

}  // namespace

ChassisNode::ChassisNode()
: rclcpp::Node("chassis_driver")
{
  const std::string port = declare_parameter<std::string>("serial_port", "/dev/chassis_can");
  wheel_radius_ = declare_parameter<double>("wheel_radius", 0.0825);
  track_width_ = declare_parameter<double>("track_width", 0.45);
  max_rpm_ = declare_parameter<double>("max_rpm", 10.0);
  max_linear_ = declare_parameter<double>("max_linear_speed", 0.08);
  max_angular_ = declare_parameter<double>("max_angular_speed", 0.6);
  cmd_timeout_ = declare_parameter<double>("cmd_vel_timeout", 0.25);
  status_timeout_ = declare_parameter<double>("status_timeout", 0.5);
  telemetry_timeout_ = declare_parameter<double>("telemetry_timeout", 0.35);
  control_period_ = declare_parameter<double>("control_period", 0.05);
  publish_odom_tf_ = declare_parameter<bool>("publish_odom_tf", true);
  publish_joint_states_ = declare_parameter<bool>("publish_joint_states", true);
  odom_source_ = declare_parameter<std::string>("odom_source", "encoder");
  odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
  base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
  imu_frame_ = declare_parameter<std::string>("imu_frame", "imu_link");

  if (!(std::isfinite(wheel_radius_) && wheel_radius_ > 0.0) ||
    !(std::isfinite(track_width_) && track_width_ > 0.0) ||
    !(std::isfinite(max_rpm_) && max_rpm_ >= 0.1 && max_rpm_ <= 300.0) ||
    !(std::isfinite(max_linear_) && max_linear_ > 0.0) ||
    !(std::isfinite(max_angular_) && max_angular_ > 0.0) ||
    !(cmd_timeout_ > 0.0) || !(status_timeout_ > 0.0) || !(control_period_ > 0.0))
  {
    throw std::invalid_argument("invalid chassis geometry or limit parameters");
  }
  if (odom_source_ != "encoder" && odom_source_ != "command") {
    throw std::invalid_argument("odom_source must be 'encoder' or 'command'");
  }
  swap_sides_ = declare_parameter<bool>("swap_sides", false);
  if (odom_source_ == "command") {
    RCLCPP_WARN(
      get_logger(),
      "odom_source=command integrates commanded velocity only; use it for bench tests, "
      "not for mapping or navigation");
  }

  link_.reset(new UsbCanA(port));

  odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", rclcpp::QoS(10));
  imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("imu/data", rclcpp::SensorDataQoS());
  status_pub_ = create_publisher<chassis_interfaces::msg::ChassisStatus>(
    "chassis/status", rclcpp::QoS(10));
  joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", rclcpp::QoS(10));
  tf_broadcaster_.reset(new tf2_ros::TransformBroadcaster(*this));

  cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel", rclcpp::QoS(1).best_effort(),
    std::bind(&ChassisNode::onCmdVel, this, std::placeholders::_1));

  enable_srv_ = create_service<std_srvs::srv::SetBool>(
    "chassis/enable",
    std::bind(&ChassisNode::onEnable, this, std::placeholders::_1, std::placeholders::_2));
  reset_srv_ = create_service<std_srvs::srv::Trigger>(
    "chassis/reset_odom",
    std::bind(&ChassisNode::onResetOdom, this, std::placeholders::_1, std::placeholders::_2));

  last_odom_time_ = Clock::now();
  timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(control_period_)),
    std::bind(&ChassisNode::tick, this));

  detail_ = "motion disabled";
  RCLCPP_INFO(get_logger(), "USB-CAN-A opened on %s. Motion disabled.", port.c_str());
}

ChassisNode::~ChassisNode()
{
  try {
    disarm(false);
  } catch (const std::exception & error) {
    RCLCPP_WARN(get_logger(), "stop on shutdown failed: %s", error.what());
  }
  if (link_) {
    link_->close();
  }
}

double ChassisNode::secondsSince(TimePoint point) const
{
  return std::chrono::duration<double>(Clock::now() - point).count();
}

const char * ChassisNode::statusText(uint8_t state)
{
  switch (state) {
    case kStatusStopped: return "Stopped";
    case kStatusReady: return "Armed";
    case kStatusBusy: return "STM32 is busy or has not confirmed the last stop";
    case kStatusRejected: return "Wheel target rejected by STM32";
    case kStatusFault: return "STM32 could not confirm drive operation";
    default: return "Unexpected STM32 status";
  }
}

uint8_t ChassisNode::sendCommand(uint8_t opcode, int16_t left, int16_t right)
{
  sequence_ = static_cast<uint8_t>(sequence_ + 1);
  // Adapt the physical drive order only at the CAN boundary.
  if (swap_sides_) {
    std::swap(left, right);
  }
  link_->send(kCommandId, packCommand(opcode, sequence_, session_, left, right));
  return sequence_;
}

bool ChassisNode::requestStatus(uint8_t opcode, double timeout, uint8_t & state)
{
  const uint8_t sequence = sendCommand(opcode, 0, 0);
  const auto deadline = Clock::now() + std::chrono::duration_cast<Clock::duration>(
    std::chrono::duration<double>(timeout));
  while (Clock::now() < deadline) {
    const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
      deadline - Clock::now()).count();
    const std::vector<CanFrame> frames = link_->receive(static_cast<int>(std::max<long long>(remaining, 1)));
    for (const CanFrame & frame : frames) {
      uint8_t frame_state = 0;
      uint8_t frame_sequence = 0;
      uint16_t frame_session = 0;
      const bool is_status = unpackStatus(frame, frame_state, frame_sequence, frame_session);
      handleFrame(frame);
      if (is_status && frame_session == session_ && frame_sequence == sequence) {
        if (opcode == kOpcodeArm && frame_state == kStatusReady) {
          const bool marked = frame.data[6] == 0x50 && frame.data[7] == 0x46;
          const double rpm = marked ? readUint16(frame.data, 4) / 10.0 : kLegacyRpm;
          if (rpm < 0.1 || rpm > 300.0) {
            sendCommand(kOpcodeStop, 0, 0);
            state = kStatusRejected;
            return true;
          }
          session_rpm_ = std::min(rpm, max_rpm_);
          RCLCPP_INFO(get_logger(), "CAN2 wheel limit %.1f RPM (%s)", session_rpm_,
            marked ? "negotiated" : "legacy");
        }
        state = frame_state;
        return true;
      }
    }
  }
  return false;
}

bool ChassisNode::disarm(bool wait)
{
  armed_ = false;
  cmd_seen_ = false;
  target_left_ = 0;
  target_right_ = 0;
  if (session_ == 0) {
    return true;
  }
  bool confirmed = true;
  try {
    if (wait) {
      uint8_t state = kStatusFault;
      confirmed = requestStatus(kOpcodeStop, 1.0, state) && state == kStatusStopped;
    } else {
      sendCommand(kOpcodeStop, 0, 0);
    }
  } catch (const std::exception & error) {
    RCLCPP_WARN(get_logger(), "stop request failed: %s", error.what());
    confirmed = false;
  }
  session_ = 0;
  return confirmed;
}

void ChassisNode::onEnable(
  const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
  std::shared_ptr<std_srvs::srv::SetBool::Response> response)
{
  if (!request->data) {
    const bool confirmed = disarm(true);
    control_source_ = chassis_interfaces::msg::ChassisStatus::CONTROL_IDLE;
    detail_ = "motion disabled";
    response->success = confirmed;
    response->message = confirmed ? "Motion disabled" :
      "Stop sent; STM32 confirmation unavailable";
    return;
  }

  if (armed_) {
    response->success = true;
    response->message = "Already armed";
    return;
  }

  std::random_device device;
  std::mt19937 generator(device());
  std::uniform_int_distribution<int> distribution(1, 65535);
  session_ = static_cast<uint16_t>(distribution(generator));
  sequence_ = 0;

  uint8_t state = kStatusFault;
  bool answered = false;
  try {
    answered = requestStatus(kOpcodeArm, 2.0, state);
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "arm request failed: %s", error.what());
    session_ = 0;
    response->success = false;
    response->message = error.what();
    return;
  }

  if (!answered) {
    session_ = 0;
    response->success = false;
    response->message = "STM32 status timed out";
    return;
  }
  if (state != kStatusReady) {
    session_ = 0;
    response->success = false;
    response->message = statusText(state);
    return;
  }

  armed_ = true;
  cmd_seen_ = false;
  target_left_ = 0;
  target_right_ = 0;
  last_status_ = Clock::now();
  status_seen_ = true;
  control_source_ = chassis_interfaces::msg::ChassisStatus::CONTROL_ROS;
  detail_ = "armed, waiting for /cmd_vel";
  response->success = true;
  response->message = "Armed";
  RCLCPP_INFO(get_logger(), "Motion enabled (session %u).", session_);
}

void ChassisNode::onResetOdom(
  const std::shared_ptr<std_srvs::srv::Trigger::Request>,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  x_ = 0.0;
  y_ = 0.0;
  yaw_ = 0.0;
  response->success = true;
  response->message = "Odometry reset to the origin";
}

void ChassisNode::onCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  if (!armed_) {
    return;
  }
  const double linear = msg->linear.x;
  const double angular = msg->angular.z;
  if (!std::isfinite(linear) || !std::isfinite(angular)) {
    RCLCPP_ERROR(get_logger(), "non-finite velocity command; stopping");
    control_source_ = chassis_interfaces::msg::ChassisStatus::CONTROL_WATCHDOG_STOP;
    detail_ = "non-finite /cmd_vel";
    disarm(false);
    return;
  }
  const WheelTargets targets = inverseKinematics(
    clampValue(linear, max_linear_), clampValue(angular, max_angular_),
    wheel_radius_, track_width_, session_rpm_);
  target_left_ = targets.left;
  target_right_ = targets.right;
  last_cmd_ = Clock::now();
  cmd_seen_ = true;
  control_source_ = chassis_interfaces::msg::ChassisStatus::CONTROL_ROS;
  detail_ = "following /cmd_vel";
}

void ChassisNode::handleFrame(const CanFrame & frame)
{
  const TimePoint now = Clock::now();
  int16_t quad[4];
  int16_t triple[3];
  uint8_t ok = 0;

  if (frame.id == kStatusId) {
    uint8_t state = 0;
    uint8_t sequence = 0;
    uint16_t session = 0;
    if (!unpackStatus(frame, state, sequence, session)) {
      return;
    }
    if (session != session_ || session_ == 0) {
      return;
    }
    status_seen_ = true;
    last_status_ = now;
    stm32_state_ = state;
    if (armed_ && state != kStatusReady) {
      RCLCPP_ERROR(get_logger(), "STM32 reported %s; stopping", statusText(state));
      control_source_ = chassis_interfaces::msg::ChassisStatus::CONTROL_STM32_FAULT;
      detail_ = statusText(state);
      disarm(false);
    }
    return;
  }

  if (unpackQuad(frame, kWheelSpeedId, quad)) {
    for (int i = 0; i < 4; ++i) {
      wheel_tenths_[i] = quad[swap_sides_ ? (i ^ 2) : i];
    }
    wheel_valid_ = 0x0F;
    wheel_time_ = now;
    return;
  }

  if (unpackQuad(frame, kWheelCurrentId, quad)) {
    for (int i = 0; i < 4; ++i) {
      wheel_current_[i] = quad[swap_sides_ ? (i ^ 2) : i];
    }
    current_valid_ = 0x0F;
    current_time_ = now;
    return;
  }

  if (unpackTriple(frame, kImuAngleId, triple, ok)) {
    for (int i = 0; i < 3; ++i) {
      imu_angle_[i] = triple[i];
    }
    imu_angle_ok_ = ok;
    imu_angle_time_ = now;
    return;
  }

  if (unpackTriple(frame, kImuGyroId, triple, ok)) {
    for (int i = 0; i < 3; ++i) {
      imu_gyro_[i] = triple[i];
    }
    imu_gyro_ok_ = ok;
    imu_gyro_time_ = now;
    return;
  }

  if (unpackTriple(frame, kImuAccelId, triple, ok)) {
    for (int i = 0; i < 3; ++i) {
      imu_accel_[i] = triple[i];
    }
    imu_accel_ok_ = ok;
    imu_accel_time_ = now;
  }
}

bool ChassisNode::imuFresh() const
{
  return imu_angle_ok_ == 0 && imu_gyro_ok_ == 0 && imu_accel_ok_ == 0 &&
         secondsSince(imu_angle_time_) <= telemetry_timeout_ &&
         secondsSince(imu_gyro_time_) <= telemetry_timeout_ &&
         secondsSince(imu_accel_time_) <= telemetry_timeout_;
}

void ChassisNode::tick()
{
  const TimePoint now = Clock::now();
  bool link_ok = true;
  try {
    const std::vector<CanFrame> frames = link_->receive(0);
    for (const CanFrame & frame : frames) {
      handleFrame(frame);
    }
    link_fault_logged_ = false;
  } catch (const std::exception & error) {
    // 链路异常时不能跳过发布：上层必须能从 /chassis/status 得知底盘失联。
    // 这里只记录一次日志并解除使能，状态发布照常进行。
    link_ok = false;
    if (!link_fault_logged_) {
      RCLCPP_ERROR(get_logger(), "CAN link error: %s", error.what());
      link_fault_logged_ = true;
    }
    control_source_ = chassis_interfaces::msg::ChassisStatus::CONTROL_LINK_LOST;
    detail_ = error.what();
    armed_ = false;
    cmd_seen_ = false;
    session_ = 0;
    target_left_ = 0;
    target_right_ = 0;
  }

  if (armed_ && link_ok) {
    if (status_seen_ && secondsSince(last_status_) > status_timeout_) {
      RCLCPP_ERROR(get_logger(), "STM32 status timed out; stopping");
      control_source_ = chassis_interfaces::msg::ChassisStatus::CONTROL_LINK_LOST;
      detail_ = "STM32 status timeout";
      disarm(false);
    } else if (cmd_seen_ && secondsSince(last_cmd_) > cmd_timeout_) {
      RCLCPP_WARN(get_logger(), "/cmd_vel timed out; re-enable to move");
      control_source_ = chassis_interfaces::msg::ChassisStatus::CONTROL_WATCHDOG_STOP;
      detail_ = "/cmd_vel timeout";
      disarm(false);
    } else {
      try {
        sendCommand(kOpcodeSpeed, target_left_, target_right_);
      } catch (const std::exception & error) {
        RCLCPP_ERROR(get_logger(), "speed frame failed: %s", error.what());
        control_source_ = chassis_interfaces::msg::ChassisStatus::CONTROL_LINK_LOST;
        detail_ = error.what();
        disarm(false);
      }
    }
  }

  const double dt = std::chrono::duration<double>(now - last_odom_time_).count();
  last_odom_time_ = now;
  updateOdometry(now, dt);
  publishImu();
  publishStatus();
}

void ChassisNode::updateOdometry(TimePoint now, double dt)
{
  const bool encoder_fresh =
    wheel_valid_ == 0x0F && secondsSince(wheel_time_) <= telemetry_timeout_;
  const bool use_command = odom_source_ == "command";

  double left_tenths = 0.5 * (wheel_tenths_[0] + wheel_tenths_[1]);
  double right_tenths = 0.5 * (wheel_tenths_[2] + wheel_tenths_[3]);
  if (use_command) {
    left_tenths = target_left_;
    right_tenths = target_right_;
  }
  if (!use_command && !encoder_fresh) {
    odom_valid_ = false;
    vx_ = 0.0;
    wz_ = 0.0;
    return;
  }
  if (use_command && !armed_) {
    odom_valid_ = false;
    vx_ = 0.0;
    wz_ = 0.0;
    return;
  }

  const BodyVelocity velocity =
    forwardKinematics(left_tenths, right_tenths, wheel_radius_, track_width_);
  vx_ = velocity.linear;
  wz_ = velocity.angular;

  if (dt > 0.0 && dt < 1.0) {
    const double mid_yaw = yaw_ + wz_ * dt / 2.0;
    x_ += vx_ * std::cos(mid_yaw) * dt;
    y_ += vx_ * std::sin(mid_yaw) * dt;
    yaw_ += wz_ * dt;
    yaw_ = std::atan2(std::sin(yaw_), std::cos(yaw_));
    for (int i = 0; i < 4; ++i) {
      const double tenths = use_command ?
        (i < 2 ? target_left_ : target_right_) : wheel_tenths_[i];
      const double wheel_speed = tenths * metresPerRpm(wheel_radius_) / 10.0;
      wheel_angle_[i] += wheel_speed / wheel_radius_ * dt;
    }
  }
  odom_valid_ = true;

  const rclcpp::Time stamp = this->now();
  nav_msgs::msg::Odometry odom;
  odom.header.stamp = stamp;
  odom.header.frame_id = odom_frame_;
  odom.child_frame_id = base_frame_;
  odom.pose.pose.position.x = x_;
  odom.pose.pose.position.y = y_;
  odom.pose.pose.position.z = 0.0;
  tf2::Quaternion quaternion;
  quaternion.setRPY(0.0, 0.0, yaw_);
  odom.pose.pose.orientation.x = quaternion.x();
  odom.pose.pose.orientation.y = quaternion.y();
  odom.pose.pose.orientation.z = quaternion.z();
  odom.pose.pose.orientation.w = quaternion.w();
  odom.twist.twist.linear.x = vx_;
  odom.twist.twist.angular.z = wz_;

  // 只对实际测量的轴给出协方差，其余轴标记为不可用。
  const double unused = 1e6;
  odom.pose.covariance[0] = 0.01;
  odom.pose.covariance[7] = 0.01;
  odom.pose.covariance[14] = unused;
  odom.pose.covariance[21] = unused;
  odom.pose.covariance[28] = unused;
  odom.pose.covariance[35] = 0.05;
  odom.twist.covariance[0] = 0.01;
  odom.twist.covariance[7] = unused;
  odom.twist.covariance[14] = unused;
  odom.twist.covariance[21] = unused;
  odom.twist.covariance[28] = unused;
  odom.twist.covariance[35] = 0.05;
  odom_pub_->publish(odom);

  if (publish_odom_tf_) {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = stamp;
    transform.header.frame_id = odom_frame_;
    transform.child_frame_id = base_frame_;
    transform.transform.translation.x = x_;
    transform.transform.translation.y = y_;
    transform.transform.translation.z = 0.0;
    transform.transform.rotation = odom.pose.pose.orientation;
    tf_broadcaster_->sendTransform(transform);
  }

  if (publish_joint_states_) {
    sensor_msgs::msg::JointState joints;
    joints.header.stamp = stamp;
    joints.name.assign(kWheelJointNames, kWheelJointNames + 4);
    joints.position.assign(wheel_angle_, wheel_angle_ + 4);
    joints.velocity.resize(4);
    for (int i = 0; i < 4; ++i) {
      const double tenths = use_command ?
        (i < 2 ? target_left_ : target_right_) : wheel_tenths_[i];
      joints.velocity[i] = tenths * metresPerRpm(wheel_radius_) / 10.0 / wheel_radius_;
    }
    joint_pub_->publish(joints);
  }
  (void)now;
}

void ChassisNode::publishImu()
{
  if (!imuFresh()) {
    return;
  }
  sensor_msgs::msg::Imu imu;
  imu.header.stamp = this->now();
  imu.header.frame_id = imu_frame_;

  const double roll = imu_angle_[0] * kDegPerCount * M_PI / 180.0;
  const double pitch = imu_angle_[1] * kDegPerCount * M_PI / 180.0;
  const double yaw = imu_angle_[2] * kDegPerCount * M_PI / 180.0;
  tf2::Quaternion quaternion;
  quaternion.setRPY(roll, pitch, yaw);
  imu.orientation.x = quaternion.x();
  imu.orientation.y = quaternion.y();
  imu.orientation.z = quaternion.z();
  imu.orientation.w = quaternion.w();
  imu.orientation_covariance[0] = 0.02;
  imu.orientation_covariance[4] = 0.02;
  imu.orientation_covariance[8] = 0.05;

  imu.angular_velocity.x = imu_gyro_[0] * kDegPerSecondPerCount * M_PI / 180.0;
  imu.angular_velocity.y = imu_gyro_[1] * kDegPerSecondPerCount * M_PI / 180.0;
  imu.angular_velocity.z = imu_gyro_[2] * kDegPerSecondPerCount * M_PI / 180.0;
  imu.angular_velocity_covariance[0] = 0.01;
  imu.angular_velocity_covariance[4] = 0.01;
  imu.angular_velocity_covariance[8] = 0.01;

  imu.linear_acceleration.x = imu_accel_[0] * kGPerCount * kGravity;
  imu.linear_acceleration.y = imu_accel_[1] * kGPerCount * kGravity;
  imu.linear_acceleration.z = imu_accel_[2] * kGPerCount * kGravity;
  imu.linear_acceleration_covariance[0] = 0.05;
  imu.linear_acceleration_covariance[4] = 0.05;
  imu.linear_acceleration_covariance[8] = 0.05;

  imu_pub_->publish(imu);
}

void ChassisNode::publishStatus()
{
  chassis_interfaces::msg::ChassisStatus status;
  status.header.stamp = this->now();
  status.header.frame_id = base_frame_;
  status.control_source = control_source_;
  status.stm32_state = stm32_state_;
  status.armed = armed_;
  status.stm32_online = status_seen_ && secondsSince(last_status_) <= status_timeout_;
  status.odom_valid = odom_valid_;
  status.imu_online = imuFresh();
  status.wheel_valid_mask = wheel_valid_;
  status.current_valid_mask = current_valid_;
  for (int i = 0; i < 4; ++i) {
    status.wheel_speed_tenths_rpm[i] = wheel_tenths_[i];
    status.wheel_current_tenths_amp[i] = wheel_current_[i];
  }
  status.detail = detail_;
  status_pub_->publish(status);
}

}  // namespace chassis_driver
