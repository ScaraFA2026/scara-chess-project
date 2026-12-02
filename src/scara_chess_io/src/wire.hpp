#pragma once

#include <linux/can.h>
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <vector>

namespace wire {
constexpr canid_t command_id = 0x350;
constexpr canid_t command_ack_id = 0x351;
constexpr canid_t event_id = 0x352;
constexpr canid_t event_ack_id = 0x353;
constexpr uint8_t version = 2;
constexpr uint8_t invalid = 2;
constexpr uint8_t ack_timeout = 255;  // ROS-local status only

inline canfd_frame header(canid_t id, uint8_t opcode, uint16_t seq, uint8_t len) {
  canfd_frame f{};
  f.can_id = id;
  f.len = len;
  f.flags = CANFD_BRS;
  f.data[0] = version;
  f.data[1] = opcode;
  f.data[2] = static_cast<uint8_t>(seq);
  f.data[3] = static_cast<uint8_t>(seq >> 8);
  return f;
}

inline uint16_t sequence(const canfd_frame &f) {
  return static_cast<uint16_t>(f.data[2] | (f.data[3] << 8));
}

inline std::optional<canfd_frame> command(uint8_t op, uint16_t seq,
                                         const std::vector<uint8_t> &payload) {
  size_t n = payload.size();
  uint8_t length;
  switch (op) {
    case 1: case 2: case 3: case 4: case 5: case 10:
      if (n != 0) return {};
      length = 4;
      break;
    case 6:
      if (n != 28 && n != 56) return {};
      length = (n == 28 ? 32 : 64);
      break;
    case 7: case 8:
      if (n != 1) return {};
      length = 5;
      break;
    case 9:
      if (n != 12 && n != 20) return {};
      length = static_cast<uint8_t>(4+n);
      break;
    default: return {};
  }
  auto f = header(command_id, op, seq, length);
  std::copy(payload.begin(), payload.end(), f.data + 4);
  return f;
}

inline bool valid_header(const canfd_frame &f) {
  return f.len >= 4 && f.len <= CANFD_MAX_DLEN && (f.flags & CANFD_BRS) &&
         f.data[0] == version;
}

inline bool valid_event(const canfd_frame &f) {
  if (f.can_id != event_id || !valid_header(f)) return false;
  switch (f.data[1]) {
    case 1: case 3: return f.len == 6;  // SETUP(Elo), DONE(MOVE seq)
    case 2: case 5: return f.len == 4;  // END_TURN, NEW_GAME
    case 4: return f.len == 5;          // FAULT(code)
    default: return false;
  }
}

inline bool valid_ack(const canfd_frame &f) {
  return f.can_id == command_ack_id && valid_header(f) && f.len == 5 && f.data[4] <= 3;
}

inline canfd_frame event_ack(const canfd_frame &event, uint8_t status) {
  auto reply = header(event_ack_id, event.data[1], sequence(event), 5);
  reply.data[4] = status;
  return reply;
}

class EventHistory {
 public:
  enum class Result { fresh, duplicate, conflict };
  Result record(const canfd_frame &f) {
    for (const auto &old : recent_) {
      if (sequence(old) == sequence(f) && old.data[1] == f.data[1]) {
        if (old.len == f.len && std::equal(old.data + 4, old.data + old.len, f.data + 4)) {
          return Result::duplicate;
        }
        return Result::conflict;
      }
    }
    if (recent_.size() >= 64) recent_.pop_front();
    recent_.push_back(f);
    return Result::fresh;
  }
 private:
  std::deque<canfd_frame> recent_;
};
}  // namespace wire
