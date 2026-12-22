#ifndef CHASSIS_DRIVER__USB_CAN_A_HPP_
#define CHASSIS_DRIVER__USB_CAN_A_HPP_

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace chassis_driver
{

/// 一帧标准 CAN 数据帧。
struct CanFrame
{
  uint32_t id{0};
  std::vector<uint8_t> data;
};

/// Waveshare USB-CAN-A（CH341 串口芯片）的变长串口协议封装。
/// 帧格式：0xAA | 0xC0|DLC | ID(小端 2 字节) | 数据 | 0x55。
class UsbCanA
{
public:
  explicit UsbCanA(const std::string & port);
  ~UsbCanA();

  UsbCanA(const UsbCanA &) = delete;
  UsbCanA & operator=(const UsbCanA &) = delete;

  /// 发送一帧标准帧，data 长度不得超过 8 字节。
  void send(uint32_t can_id, const std::vector<uint8_t> & data);

  /// 读取并解析当前已经到达的帧。timeout_ms 为 0 时立即返回。
  std::vector<CanFrame> receive(int timeout_ms);

  void close();
  bool isOpen() const;

private:
  void writeAll(const std::vector<uint8_t> & packet);
  void parse(std::vector<CanFrame> & frames);

  int fd_;
  std::vector<uint8_t> buffer_;
};

}  // namespace chassis_driver

#endif  // CHASSIS_DRIVER__USB_CAN_A_HPP_
