#pragma once

// Неблокирующий UDP-сокет к одному адресу робота (Linux).

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <system_error>

namespace go1_hardware
{

inline sockaddr_in make_endpoint(const std::string & ip, int port)
{
  if (port < 0 || port > 65535) {
    throw std::invalid_argument("UDP port must be between 0 and 65535");
  }
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(static_cast<std::uint16_t>(port));
  if (inet_pton(AF_INET, ip.c_str(), &address.sin_addr) != 1 ||
    address.sin_addr.s_addr == INADDR_ANY)
  {
    throw std::invalid_argument("'" + ip + "' is not an explicit IPv4 address");
  }
  return address;
}

class UdpLink
{
public:
  UdpLink(const sockaddr_in & local, const sockaddr_in & peer)
  : fd_(socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0)), peer_(peer)
  {
    if (fd_ == -1) {
      throw std::system_error(errno, std::generic_category(), "socket");
    }
    if (bind(fd_, reinterpret_cast<const sockaddr *>(&local), sizeof(local)) == -1) {
      const int error = errno;
      close(fd_);
      throw std::system_error(error, std::generic_category(), "bind");
    }
  }

  ~UdpLink() {close(fd_);}
  UdpLink(const UdpLink &) = delete;
  UdpLink & operator=(const UdpLink &) = delete;

  // true, если датаграмма целиком передана ядру. Доставку UDP не подтверждает.
  bool send(const std::uint8_t * data, std::size_t size)
  {
    const auto sent = sendto(
      fd_, data, size, 0, reinterpret_cast<const sockaddr *>(&peer_), sizeof(peer_));
    if (sent >= 0 && static_cast<std::size_t>(sent) == size) {
      ++sent_;
      return true;
    }
    ++send_errors_;
    return false;
  }

  // Вызывает handler(data, size) для каждой ожидающей датаграммы от робота, не больше max_packets.
  template<typename Handler>
  std::size_t drain(Handler && handler, std::size_t max_packets = 64)
  {
    std::size_t delivered = 0;
    for (std::size_t attempt = 0; attempt < max_packets; ++attempt) {
      sockaddr_in sender{};
      socklen_t sender_size = sizeof(sender);
      const auto size = recvfrom(
        fd_, buffer_.data(), buffer_.size(), MSG_TRUNC,
        reinterpret_cast<sockaddr *>(&sender), &sender_size);
      if (size < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
          break;
        }
        if (errno == EINTR) {
          continue;
        }
        throw std::system_error(errno, std::generic_category(), "recvfrom");
      }
      if (sender.sin_addr.s_addr != peer_.sin_addr.s_addr || sender.sin_port != peer_.sin_port) {
        ++foreign_;
        continue;
      }
      if (static_cast<std::size_t>(size) > buffer_.size()) {
        ++truncated_;
        continue;
      }
      ++received_;
      ++delivered;
      handler(buffer_.data(), static_cast<std::size_t>(size));
    }
    return delivered;
  }

  std::uint64_t sent() const {return sent_;}
  std::uint64_t send_errors() const {return send_errors_;}
  std::uint64_t received() const {return received_;}
  std::uint64_t foreign() const {return foreign_;}

private:
  int fd_;
  sockaddr_in peer_;
  std::array<std::uint8_t, 2048> buffer_{};
  std::uint64_t sent_ = 0;
  std::uint64_t send_errors_ = 0;
  std::uint64_t received_ = 0;
  std::uint64_t foreign_ = 0;
  std::uint64_t truncated_ = 0;
};

}  // namespace go1_hardware
