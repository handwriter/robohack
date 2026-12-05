#include "low_state_wire.hpp"

#include <arpa/inet.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <system_error>

#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"

namespace go1_hardware
{
namespace
{

using SystemClock = std::chrono::system_clock;
using SteadyClock = std::chrono::steady_clock;
using unitree_go::msg::LowState;

sockaddr_in endpoint(const std::string & ip, int port)
{
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(port);
  if (inet_pton(AF_INET, ip.c_str(), &address.sin_addr) != 1 ||
    address.sin_addr.s_addr == INADDR_ANY)
  {
    throw std::invalid_argument("local_ip and peer_ip must be explicit IPv4 addresses");
  }
  return address;
}

class UdpSocket
{
public:
  UdpSocket() : fd_(socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0))
  {
    if (fd_ == -1) {
      throw std::system_error(errno, std::generic_category(), "socket");
    }
  }

  ~UdpSocket() {close(fd_);}
  UdpSocket(const UdpSocket &) = delete;
  UdpSocket & operator=(const UdpSocket &) = delete;
  int fd() const {return fd_;}

private:
  int fd_;
};

std::optional<SystemClock::time_point> received_at(msghdr & message)
{
  for (auto * header = CMSG_FIRSTHDR(&message); header; header = CMSG_NXTHDR(&message, header)) {
    if (header->cmsg_level != SOL_SOCKET || header->cmsg_type != SCM_TIMESTAMP ||
      header->cmsg_len != CMSG_LEN(sizeof(timeval)))
    {
      continue;
    }
    timeval timestamp;
    std::memcpy(&timestamp, CMSG_DATA(header), sizeof(timestamp));
    return SystemClock::time_point{
      std::chrono::seconds(timestamp.tv_sec) + std::chrono::microseconds(timestamp.tv_usec)};
  }
  return std::nullopt;
}

class PassiveReceiver
{
public:
  PassiveReceiver(sockaddr_in local, sockaddr_in peer, std::chrono::milliseconds timeout)
  : peer_(peer), timeout_(timeout)
  {
    const int enabled = 1;
    if (setsockopt(socket_.fd(), SOL_SOCKET, SO_TIMESTAMP, &enabled, sizeof(enabled)) == -1) {
      throw std::system_error(errno, std::generic_category(), "setsockopt SO_TIMESTAMP");
    }
    if (bind(socket_.fd(), reinterpret_cast<const sockaddr *>(&local), sizeof(local)) == -1) {
      throw std::system_error(errno, std::generic_category(), "bind");
    }
  }

  std::optional<LowState> read_latest()
  {
    std::optional<LowState> latest;
    SteadyClock::time_point expires_at;
    auto latest_tick = last_tick_;
    for (int attempt = 0; attempt < 64; ++attempt) {
      std::array<std::uint8_t, LOW_STATE_MAX_DATAGRAM_SIZE> packet;
      sockaddr_in sender{};
      alignas(cmsghdr) std::array<char, CMSG_SPACE(sizeof(timeval))> control;
      iovec payload{packet.data(), packet.size()};
      msghdr message{};
      message.msg_name = &sender;
      message.msg_namelen = sizeof(sender);
      message.msg_iov = &payload;
      message.msg_iovlen = 1;
      message.msg_control = control.data();
      message.msg_controllen = control.size();
      const auto size = recvmsg(socket_.fd(), &message, 0);
      if (size == -1) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
          break;
        }
        if (errno == EINTR) {
          continue;
        }
        throw std::system_error(errno, std::generic_category(), "recvmsg");
      }
      if (message.msg_flags & (MSG_TRUNC | MSG_CTRUNC) ||
        sender.sin_addr.s_addr != peer_.sin_addr.s_addr || sender.sin_port != peer_.sin_port)
      {
        continue;
      }
      const auto stamp = received_at(message);
      const auto wall_now = SystemClock::now();
      const auto steady_now = SteadyClock::now();
      if (!stamp || *stamp > wall_now || wall_now - *stamp > timeout_) {
        continue;
      }
      auto state = decode_low_state(packet.data(), static_cast<std::size_t>(size));
      if (!state) {
        continue;
      }
      if (latest_tick && !is_newer_tick(state->tick, *latest_tick)) {
        continue;
      }
      expires_at = steady_now + (timeout_ - (wall_now - *stamp));
      latest_tick = state->tick;
      latest = std::move(state);
    }
    if (!latest || SteadyClock::now() > expires_at) {
      return std::nullopt;
    }
    last_tick_ = latest_tick;
    return latest;
  }

private:
  UdpSocket socket_;
  const sockaddr_in peer_;
  const std::chrono::milliseconds timeout_;
  std::optional<std::uint32_t> last_tick_;
};

class TelemetryNode : public rclcpp::Node
{
public:
  TelemetryNode() : Node("go1_telemetry")
  {
    rcl_interfaces::msg::ParameterDescriptor startup_only;
    startup_only.read_only = true;
    const auto local_ip = declare_parameter<std::string>("local_ip", "", startup_only);
    const auto peer_ip =
      declare_parameter<std::string>("peer_ip", "192.168.123.10", startup_only);
    const auto local_port = integer_parameter("local_port", 8090, 65535, startup_only);
    const auto peer_port = integer_parameter("peer_port", 8007, 65535, startup_only);
    const auto poll_hz = integer_parameter("poll_hz", 200, 1000, startup_only);
    const auto timeout_ms = integer_parameter("state_timeout_ms", 20, 1000, startup_only);
    receiver_ = std::make_unique<PassiveReceiver>(
      endpoint(local_ip, local_port), endpoint(peer_ip, peer_port),
      std::chrono::milliseconds(timeout_ms));
    publisher_ = create_publisher<LowState>("/lowstate", rclcpp::QoS(1).best_effort());
    timer_ = create_wall_timer(std::chrono::microseconds(1000000 / poll_hz), [this] {
      try {
        if (auto state = receiver_->read_latest()) {
          publisher_->publish(*state);
        }
      } catch (const std::system_error & error) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.what());
      }
    });
    RCLCPP_INFO(get_logger(), "Listening passively on %s:%d", local_ip.c_str(), local_port);
  }

private:
  int integer_parameter(
    const std::string & name, int initial_value, int max,
    const rcl_interfaces::msg::ParameterDescriptor & descriptor)
  {
    const auto value = declare_parameter<std::int64_t>(name, initial_value, descriptor);
    if (value < 1 || value > max) {
      throw std::invalid_argument(name + " must be between 1 and " + std::to_string(max));
    }
    return static_cast<int>(value);
  }

  std::unique_ptr<PassiveReceiver> receiver_;
  rclcpp::Publisher<LowState>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace
}  // namespace go1_hardware

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int status = 0;
  try {
    rclcpp::spin(std::make_shared<go1_hardware::TelemetryNode>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("go1_telemetry"), "%s", error.what());
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
