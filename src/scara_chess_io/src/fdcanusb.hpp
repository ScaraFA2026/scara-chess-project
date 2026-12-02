#pragma once

#include <linux/can.h>
#include <fcntl.h>
#include <sys/file.h>
#include <termios.h>
#include <unistd.h>
#include <charconv>
#include <optional>
#include <sstream>
#include <string>

namespace fdcanusb {
inline int open_device(const std::string& path) {
  const int fd = open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd < 0) return -1;
  termios tty{};
  if (flock(fd, LOCK_EX | LOCK_NB) == 0 && tcgetattr(fd, &tty) == 0) {
    cfmakeraw(&tty);
    tty.c_cflag |= CLOCAL | CREAD;
    cfsetispeed(&tty, B115200);
    cfsetospeed(&tty, B115200);
    if (tcsetattr(fd, TCSANOW, &tty) == 0 && tcflush(fd, TCIFLUSH) == 0) return fd;
  }
  close(fd);
  return -1;
}

inline std::string command(const canfd_frame& frame) {
  constexpr char hex[] = "0123456789abcdef";
  std::ostringstream line;
  line << "can send " << std::hex << frame.can_id << " ";
  for (unsigned i = 0; i < frame.len; ++i)
    line << hex[frame.data[i] >> 4] << hex[frame.data[i] & 15];
  line << " BF\n";
  return line.str();
}

inline std::optional<canfd_frame> decode(const std::string& line) {
  std::istringstream fields(line);
  std::string kind, id, bytes, flag;
  canfd_frame frame{};
  if (!(fields >> kind >> id >> bytes) || kind != "rcv" ||
      bytes.size() > 2 * CANFD_MAX_DLEN || bytes.size() % 2) return {};
  const auto hex = [](const std::string& s, auto& value) {
    const auto end = s.data()+s.size();
    const auto result = std::from_chars(s.data(),end,value,16);
    return result.ec == std::errc{} && result.ptr == end;
  };
  if (!hex(id, frame.can_id) || (frame.can_id != 0x351 && frame.can_id != 0x352)) return {};
  while (fields >> flag) {
    if (flag == "E" || flag == "R" || flag == "b" || flag == "f") return {};
    if (flag == "B") frame.flags |= CANFD_BRS;
  }
  if (!(frame.flags & CANFD_BRS)) return {};
  frame.len = bytes.size()/2;
  for (unsigned i = 0; i < frame.len; ++i)
    if (!hex(bytes.substr(2*i,2),frame.data[i])) return {};
  return frame;
}
}
