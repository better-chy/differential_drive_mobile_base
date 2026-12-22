#ifndef CHASSIS_DRIVER__CAN_PROTOCOL_HPP_
#define CHASSIS_DRIVER__CAN_PROTOCOL_HPP_

#include <cstddef>
#include <cstdint>
#include <vector>

#include "chassis_driver/usb_can_a.hpp"

namespace chassis_driver
{

/// Jetson -> STM32：运动控制命令（固件已实现）。
constexpr uint32_t kCommandId = 0x310;
/// STM32 -> Jetson：状态应答（固件已实现）。
constexpr uint32_t kStatusId = 0x311;
/// STM32 -> Jetson：四轮实际轮速，单位 0.1 RPM（需固件 v2 支持）。
constexpr uint32_t kWheelSpeedId = 0x312;
/// STM32 -> Jetson：四轮实际电流，单位 0.1 A（需固件 v2 支持）。
constexpr uint32_t kWheelCurrentId = 0x313;
/// STM32 -> Jetson：JY901P 欧拉角原始值（需固件 v2 支持）。
constexpr uint32_t kImuAngleId = 0x314;
/// STM32 -> Jetson：JY901P 角速度原始值（需固件 v2 支持）。
constexpr uint32_t kImuGyroId = 0x315;
/// STM32 -> Jetson：JY901P 加速度原始值（需固件 v2 支持）。
constexpr uint32_t kImuAccelId = 0x316;
/// STM32 -> Jetson：JY901P 磁场原始值（需固件 v2 支持，可选）。
constexpr uint32_t kImuMagId = 0x317;

enum CommandOpcode : uint8_t
{
  kOpcodeStop = 0,
  kOpcodeArm = 1,
  kOpcodeSpeed = 2,
};

enum Stm32Status : uint8_t
{
  kStatusStopped = 0,
  kStatusReady = 1,
  kStatusBusy = 2,
  kStatusRejected = 3,
  kStatusFault = 4,
};

inline int16_t readInt16(const std::vector<uint8_t> & data, size_t index)
{
  return static_cast<int16_t>(
    static_cast<uint16_t>(data[index]) | (static_cast<uint16_t>(data[index + 1]) << 8));
}

inline uint16_t readUint16(const std::vector<uint8_t> & data, size_t index)
{
  return static_cast<uint16_t>(data[index] | (data[index + 1] << 8));
}

/// 0x310 命令帧：opcode | seq | session(小端) | 左轮目标(0.1 RPM) | 右轮目标(0.1 RPM)。
inline std::vector<uint8_t> packCommand(
  uint8_t opcode, uint8_t sequence, uint16_t session, int16_t left, int16_t right)
{
  std::vector<uint8_t> data(8, 0);
  data[0] = opcode;
  data[1] = sequence;
  data[2] = static_cast<uint8_t>(session & 0xFF);
  data[3] = static_cast<uint8_t>((session >> 8) & 0xFF);
  data[4] = static_cast<uint8_t>(static_cast<uint16_t>(left) & 0xFF);
  data[5] = static_cast<uint8_t>((static_cast<uint16_t>(left) >> 8) & 0xFF);
  data[6] = static_cast<uint8_t>(static_cast<uint16_t>(right) & 0xFF);
  data[7] = static_cast<uint8_t>((static_cast<uint16_t>(right) >> 8) & 0xFF);
  return data;
}

/// 0x311 状态帧：state | seq | session(小端) | 保留。
inline bool unpackStatus(
  const CanFrame & frame, uint8_t & state, uint8_t & sequence, uint16_t & session)
{
  if (frame.id != kStatusId || frame.data.size() != 8) {
    return false;
  }
  state = frame.data[0];
  sequence = frame.data[1];
  session = readUint16(frame.data, 2);
  return true;
}

/// 0x312 / 0x313：四个 int16，顺序为 左前、左后、右前、右后。
inline bool unpackQuad(const CanFrame & frame, uint32_t expected_id, int16_t out[4])
{
  if (frame.id != expected_id || frame.data.size() != 8) {
    return false;
  }
  for (size_t i = 0; i < 4; ++i) {
    out[i] = readInt16(frame.data, i * 2);
  }
  return true;
}

/// 0x314 / 0x315 / 0x316：三轴 int16 原始值，data[6] 为读取状态（0 表示成功）。
inline bool unpackTriple(const CanFrame & frame, uint32_t expected_id, int16_t out[3], uint8_t & ok)
{
  if (frame.id != expected_id || frame.data.size() != 8) {
    return false;
  }
  for (size_t i = 0; i < 3; ++i) {
    out[i] = readInt16(frame.data, i * 2);
  }
  ok = frame.data[6];
  return true;
}

}  // namespace chassis_driver

#endif  // CHASSIS_DRIVER__CAN_PROTOCOL_HPP_
