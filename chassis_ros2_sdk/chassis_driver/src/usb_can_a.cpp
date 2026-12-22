#include "chassis_driver/usb_can_a.hpp"

#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <stdexcept>

namespace chassis_driver
{
namespace
{

/// 厂商 Linux 示例配置：500 kbit/s、标准帧、正常模式、无滤波、关闭自动重发。
std::vector<uint8_t> adapterSettings()
{
  std::vector<uint8_t> settings{0x12, 0x03, 0x01};
  settings.insert(settings.end(), 8, 0x00);
  settings.push_back(0x00);
  settings.push_back(0x01);
  settings.insert(settings.end(), 4, 0x00);
  return settings;
}

std::vector<uint8_t> configurationPacket()
{
  const std::vector<uint8_t> settings = adapterSettings();
  std::vector<uint8_t> packet{0xAA, 0x55};
  packet.insert(packet.end(), settings.begin(), settings.end());
  uint8_t sum = 0;
  for (uint8_t byte : settings) {
    sum = static_cast<uint8_t>(sum + byte);
  }
  packet.push_back(sum);
  return packet;
}

}  // namespace

UsbCanA::UsbCanA(const std::string & port)
: fd_(-1)
{
  fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    throw std::runtime_error("cannot open " + port + ": " + std::strerror(errno));
  }
  try {
    ::ioctl(fd_, TIOCEXCL);
    termios tio{};
    if (::tcgetattr(fd_, &tio) != 0) {
      throw std::runtime_error(std::string("tcgetattr failed: ") + std::strerror(errno));
    }
    ::cfmakeraw(&tio);
    tio.c_cflag |= (CLOCAL | CREAD | CS8);
    tio.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS);
    tio.c_iflag &= ~(IXON | IXOFF | IXANY | ICRNL | INLCR);
    tio.c_oflag &= ~OPOST;
    tio.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    ::cfsetispeed(&tio, B2000000);
    ::cfsetospeed(&tio, B2000000);
    if (::tcsetattr(fd_, TCSAFLUSH, &tio) != 0) {
      throw std::runtime_error(std::string("tcsetattr failed: ") + std::strerror(errno));
    }
    writeAll(configurationPacket());
    ::tcdrain(fd_);
    ::usleep(100000);
  } catch (...) {
    ::close(fd_);
    fd_ = -1;
    throw;
  }
}

UsbCanA::~UsbCanA()
{
  close();
}

bool UsbCanA::isOpen() const
{
  return fd_ >= 0;
}

void UsbCanA::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

void UsbCanA::writeAll(const std::vector<uint8_t> & packet)
{
  size_t written = 0;
  while (written < packet.size()) {
    const ssize_t count = ::write(fd_, packet.data() + written, packet.size() - written);
    if (count > 0) {
      written += static_cast<size_t>(count);
      continue;
    }
    if (count < 0 && errno == EINTR) {
      continue;
    }
    if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      continue;
    }
    throw std::runtime_error(std::string("USB-CAN write failed: ") + std::strerror(errno));
  }
}

void UsbCanA::send(uint32_t can_id, const std::vector<uint8_t> & data)
{
  if (data.size() > 8) {
    throw std::invalid_argument("CAN frame data longer than 8 bytes");
  }
  if (can_id > 0x7FF) {
    throw std::invalid_argument("only standard CAN identifiers are supported");
  }
  std::vector<uint8_t> packet;
  packet.reserve(data.size() + 5);
  packet.push_back(0xAA);
  packet.push_back(static_cast<uint8_t>(0xC0 | data.size()));
  packet.push_back(static_cast<uint8_t>(can_id & 0xFF));
  packet.push_back(static_cast<uint8_t>((can_id >> 8) & 0xFF));
  packet.insert(packet.end(), data.begin(), data.end());
  packet.push_back(0x55);
  writeAll(packet);
}

std::vector<CanFrame> UsbCanA::receive(int timeout_ms)
{
  std::vector<CanFrame> frames;
  fd_set readable;
  FD_ZERO(&readable);
  FD_SET(fd_, &readable);
  timeval timeout{};
  timeout.tv_sec = timeout_ms / 1000;
  timeout.tv_usec = (timeout_ms % 1000) * 1000;
  const int ready = ::select(fd_ + 1, &readable, nullptr, nullptr, &timeout);
  if (ready > 0) {
    uint8_t chunk[512];
    const ssize_t count = ::read(fd_, chunk, sizeof(chunk));
    if (count == 0) {
      throw std::runtime_error("USB-CAN serial port disconnected");
    }
    if (count > 0) {
      buffer_.insert(buffer_.end(), chunk, chunk + count);
    } else if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
      throw std::runtime_error(std::string("USB-CAN read failed: ") + std::strerror(errno));
    }
  }
  parse(frames);
  return frames;
}

void UsbCanA::parse(std::vector<CanFrame> & frames)
{
  size_t index = 0;
  while (index < buffer_.size()) {
    const auto start = std::find(buffer_.begin() + static_cast<long>(index), buffer_.end(), 0xAA);
    if (start == buffer_.end()) {
      buffer_.clear();
      return;
    }
    index = static_cast<size_t>(std::distance(buffer_.begin(), start));
    if (buffer_.size() - index < 2) {
      break;
    }
    const uint8_t flags = buffer_[index + 1];
    if (flags == 0x55) {
      // 配置或状态包固定 20 字节，直接跳过。
      if (buffer_.size() - index < 20) {
        break;
      }
      index += 20;
      continue;
    }
    const uint8_t dlc = static_cast<uint8_t>(flags & 0x0F);
    if ((flags & 0xC0) != 0xC0 || dlc > 8) {
      ++index;
      continue;
    }
    const size_t id_size = (flags & 0x20) ? 4 : 2;
    const size_t data_size = (flags & 0x10) ? 0 : dlc;
    const size_t size = 3 + id_size + data_size;
    if (buffer_.size() - index < size) {
      break;
    }
    if (buffer_[index + size - 1] != 0x55) {
      ++index;
      continue;
    }
    if ((flags & 0xF0) == 0xC0 && id_size == 2) {
      const uint32_t can_id =
        static_cast<uint32_t>(buffer_[index + 2]) |
        (static_cast<uint32_t>(buffer_[index + 3]) << 8);
      if (can_id <= 0x7FF) {
        CanFrame frame;
        frame.id = can_id;
        frame.data.assign(
          buffer_.begin() + static_cast<long>(index + 2 + id_size),
          buffer_.begin() + static_cast<long>(index + size - 1));
        frames.push_back(frame);
      }
    }
    index += size;
  }
  buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<long>(index));
}

}  // namespace chassis_driver
