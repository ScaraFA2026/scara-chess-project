#include "wire.hpp"
#include "fdcanusb.hpp"

#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <map>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <scara_chess_interfaces/msg/pcb_message.hpp>

using namespace std::chrono_literals;
using Msg = scara_chess_interfaces::msg::PcbMessage;
using Clock = std::chrono::steady_clock;

class PcbNode : public rclcpp::Node {
 public:
  PcbNode() : Node("pcb_node") {
    interface_ = declare_parameter<std::string>("can_interface", "can0");
    usb_ = interface_.rfind("/dev/", 0) == 0;
    ack_ = create_publisher<Msg>("chess/pcb/ack", 20);
    event_ = create_publisher<Msg>("chess/pcb/event", 20);
    command_ = create_subscription<Msg>("chess/pcb/command", 20,
        [this](Msg::ConstSharedPtr m) { send_command(*m); });
    poll_ = create_wall_timer(10ms, [this] { poll_bus(); });
  }

  ~PcbNode() override { close_bus(); }

 private:
  void close_bus() {
    if (socket_ >= 0) close(socket_);
    socket_ = -1;
  }

  bool open_bus() {
    if (usb_) {
      serial_line_.clear();
      discard_line_ = false;
      socket_ = fdcanusb::open_device(interface_);
      return socket_ >= 0;
    }
    unsigned index = if_nametoindex(interface_.c_str());
    if (!index) return false;
    socket_ = socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
    if (socket_ < 0) return false;
    constexpr canid_t mask = CAN_SFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG;
    const can_filter filters[] = {{wire::command_ack_id, mask}, {wire::event_id, mask}};
    const int enabled = 1;
    sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = static_cast<int>(index);
    if (setsockopt(socket_, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enabled, sizeof(enabled)) < 0 ||
        setsockopt(socket_, SOL_CAN_RAW, CAN_RAW_FILTER, filters, sizeof(filters)) < 0 ||
        bind(socket_, reinterpret_cast<const sockaddr *>(&addr), sizeof(addr)) < 0) {
      close_bus();
      return false;
    }
    return true;
  }

  bool transmit(const canfd_frame &f) {
    if (socket_ < 0) return false;
    if (usb_) {
      const auto line = fdcanusb::command(f);
      if (write(socket_, line.data(), line.size()) == static_cast<ssize_t>(line.size())) return true;
      // Terminate a partial command. Its PCB ACK deadline still applies.
      if (write(socket_, "\n", 1) < 0)
        RCLCPP_WARN(get_logger(), "USB CAN adapter disconnected during transmit");
      close_bus();
      return false;
    }
    const auto n = write(socket_, &f, CANFD_MTU);
    if (n == CANFD_MTU) return true;
    const int error = errno;
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "CAN write on %s: %s",
                         interface_.c_str(), std::strerror(error));
    if (error == ENETDOWN || error == ENODEV) close_bus();
    return false;
  }

  void reply(uint8_t op, uint16_t seq, uint8_t status) {
    Msg m;
    m.opcode = op;
    m.seq = seq;
    m.data = {status};
    ack_->publish(m);
  }

  void send_command(const Msg &m) {
    const auto frame = wire::command(m.opcode, m.seq, m.data);
    if (!frame) {
      reply(m.opcode, m.seq, wire::invalid);
      return;
    }
    // A duplicate ROS delivery must never enqueue the same physical motion twice.
    if (pending_.count(m.seq)) return;
    pending_.emplace(m.seq, Pending{m.opcode, Clock::now() + 2s});
    if (m.opcode == 1) connecting_ = m.seq;
    if (socket_ < 0) open_bus();
    transmit(*frame);
  }

  void receive(const canfd_frame &f) {
    if (wire::valid_ack(f)) {
      const auto seq = wire::sequence(f);
      const auto it = pending_.find(seq);
      if (it != pending_.end() && it->second.op == f.data[1]) {
        reply(f.data[1], seq, f.data[4]);
        pending_.erase(it);
        finish_connect(seq, f.data[4]);
      }
      return;
    }
    if (f.can_id != wire::event_id || !wire::valid_header(f)) return;
    if (!wire::valid_event(f)) {
      transmit(wire::event_ack(f, wire::invalid));
      return;
    }
    if (connecting_) {
      // The PCB can signal a local fault before its CONNECT ACK reaches us.
      // It retries unacknowledged events. Buffer distinct frames until the
      // ACK establishes which session owns the recycled event sequence.
      const auto same = [&f](const canfd_frame &other) {
        return f.len == other.len && std::equal(f.data, f.data + f.len, other.data);
      };
      if (early_.size() < 16 && std::none_of(early_.begin(), early_.end(), same)) {
        early_.push_back(f);
      }
      return;
    }
    handle_event(f);
  }

  void finish_connect(uint16_t seq, uint8_t status) {
    if (connecting_ != seq) return;
    connecting_.reset();
    if (status == 0) events_ = {};
    for (const auto &event : early_) handle_event(event);
    early_.clear();
  }

  void handle_event(const canfd_frame &f) {
    // Let the PCB retain its pending event if the orchestrator is unavailable.
    if (event_->get_subscription_count() == 0) return;
    const auto result = events_.record(f);
    if (result == wire::EventHistory::Result::fresh) {
      Msg m;
      m.opcode = f.data[1];
      m.seq = wire::sequence(f);
      m.data.assign(f.data + 4, f.data + f.len);
      event_->publish(m);
    }
    const auto status = result == wire::EventHistory::Result::conflict ? wire::invalid : 0;
    transmit(wire::event_ack(f, status));
  }

  void poll_usb() {
    char buffer[1024];
    for (int batch=0; batch<8; ++batch) {
      const auto n = read(socket_, buffer, sizeof buffer);
      if (n <= 0) {
        if (!n || (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) close_bus();
        return;
      }
      for (ssize_t i=0; i<n; ++i) {
        if (buffer[i] == '\n') {
          if (!discard_line_) {
            if (auto frame = fdcanusb::decode(serial_line_)) receive(*frame);
          }
          serial_line_.clear();
          discard_line_ = false;
        } else if (serial_line_.size() < 256) {
          serial_line_ += buffer[i];
        } else {
          discard_line_ = true;
        }
      }
      if (socket_ < 0) return;
    }
  }

  void poll_bus() {
    const auto now = Clock::now();
    if (socket_ < 0 && now >= next_open_) {
      if (!open_bus()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "Waiting for CAN-FD interface %s", interface_.c_str());
      }
      next_open_ = now + 1s;
    }
    if (usb_ && socket_ >= 0) poll_usb();
    for (int i = 0; !usb_ && socket_ >= 0 && i < 64; ++i) {
      canfd_frame f{};
      const auto n = read(socket_, &f, sizeof(f));
      if (n < 0) {
        if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) close_bus();
        break;
      }
      if (n == CANFD_MTU) receive(f);
    }
    for (auto it = pending_.begin(); it != pending_.end();) {
      if (now >= it->second.deadline) {
        reply(it->second.op, it->first, wire::ack_timeout);
        finish_connect(it->first, wire::ack_timeout);
        it = pending_.erase(it);
      } else {
        ++it;
      }
    }
  }

  struct Pending { uint8_t op; Clock::time_point deadline; };
  std::string interface_;
  int socket_ = -1;
  bool usb_ = false, discard_line_ = false;
  std::string serial_line_;
  Clock::time_point next_open_{};
  std::map<uint16_t, Pending> pending_;
  wire::EventHistory events_;
  std::optional<uint16_t> connecting_;
  std::vector<canfd_frame> early_;
  rclcpp::Publisher<Msg>::SharedPtr ack_, event_;
  rclcpp::Subscription<Msg>::SharedPtr command_;
  rclcpp::TimerBase::SharedPtr poll_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PcbNode>());
  rclcpp::shutdown();
  return 0;
}
