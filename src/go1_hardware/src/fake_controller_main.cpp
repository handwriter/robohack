// Имитатор низкоуровневого контроллера Go1 для стенда без робота. Работает только на 127.0.0.1:
// принимает LowCmd на 127.0.0.1:8007 и шлёт LowState стоящего робота на 127.0.0.1:8090 с частотой 500 Гц.
// Суставы плавно идут к целям активных команд, чтобы T3 видел отклик.
//
//   go1_fake_controller [длительность_с=30] [минимум_активных_пакетов=0]
//
// Каждую секунду печатает принятое; код возврата 0, если нет битых пакетов и активных не меньше минимума.

#include "freedog_wire.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <thread>

namespace
{

namespace fw = go1_hardware::freedog;
using Clock = std::chrono::steady_clock;

constexpr std::size_t STATE_SIZE = 807;
constexpr std::size_t MOTOR_OFFSET = 75;
constexpr std::size_t MOTOR_STRIDE = 32;
constexpr std::size_t TICK_OFFSET = 755;
constexpr std::size_t STATE_CRC_OFFSET = 803;
constexpr std::size_t CMD_MOTOR_OFFSET = 22;
constexpr std::size_t CMD_MOTOR_STRIDE = 27;
constexpr std::size_t CMD_CRC_OFFSET = 610;
constexpr std::array<float, 3> HOME{0.0f, 0.9f, -1.8f};  // стойка T3: hip, thigh, calf

template<typename T>
void put(std::uint8_t * at, T value)
{
  std::memcpy(at, &value, sizeof(value));  // aarch64 и x86_64 — little-endian, как провод
}

template<typename T>
T get(const std::uint8_t * at)
{
  T value;
  std::memcpy(&value, at, sizeof(value));
  return value;
}

sockaddr_in loopback(std::uint16_t port)
{
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(port);
  inet_pton(AF_INET, "127.0.0.1", &address.sin_addr);
  return address;
}

struct Stats
{
  std::uint64_t received = 0, active = 0, idle = 0, other = 0, bad_size = 0, bad_crc = 0;
  float kp_max = 0.0f, kd_max = 0.0f, tau_max = 0.0f;
  std::array<float, 3> q_min{}, q_max{};
  void reset_window()
  {
    *this = Stats{};
    q_min.fill(std::numeric_limits<float>::infinity());
    q_max.fill(-std::numeric_limits<float>::infinity());
  }
};

}  // namespace

int main(int argc, char ** argv)
{
  const double duration = argc > 1 ? std::atof(argv[1]) : 30.0;
  const long min_active = argc > 2 ? std::atol(argv[2]) : 0;

  const int fd = socket(AF_INET, SOCK_DGRAM, 0);
  const sockaddr_in self = loopback(8007);
  const sockaddr_in driver = loopback(8090);
  if (fd < 0 || bind(fd, reinterpret_cast<const sockaddr *>(&self), sizeof(self)) != 0) {
    std::perror("bind 127.0.0.1:8007");
    return 2;
  }
  fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);

  std::array<float, fw::JOINT_COUNT> q{}, dq{}, target{};
  for (std::size_t j = 0; j < q.size(); ++j) {
    q[j] = target[j] = HOME[j % 3];
  }
  Stats window, total;
  window.reset_window();
  total.reset_window();
  bool tracking = false;
  Clock::time_point last_active{};
  std::uint32_t tick = 1000;
  std::array<std::uint8_t, STATE_SIZE> state{};
  std::array<std::uint8_t, 2048> buffer{};

  const auto period = std::chrono::microseconds(2000);
  const auto start = Clock::now();
  auto next = start;
  auto next_report = start + std::chrono::seconds(1);
  std::printf("fake controller: 127.0.0.1:8007 <- LowCmd, LowState -> 127.0.0.1:8090, %.0f s\n", duration);

  while (Clock::now() - start < std::chrono::duration<double>(duration)) {
    // Принять все пришедшие команды.
    for (;;) {
      const ssize_t size = recv(fd, buffer.data(), buffer.size(), 0);
      if (size < 0) {
        break;
      }
      for (Stats * s : {&window, &total}) {
        ++s->received;
      }
      if (static_cast<std::size_t>(size) != fw::LOW_CMD_SIZE) {
        ++window.bad_size;
        ++total.bad_size;
        continue;
      }
      const std::uint32_t expected = fw::encrypt_crc(fw::crc32_words(buffer.data(), CMD_CRC_OFFSET / 4));
      if (get<std::uint32_t>(buffer.data() + CMD_CRC_OFFSET) != expected) {
        ++window.bad_crc;
        ++total.bad_crc;
        continue;
      }
      std::size_t servo = 0, zero = 0;
      std::array<float, fw::JOINT_COUNT> commanded{};
      float kp = 0.0f;
      for (std::size_t j = 0; j < fw::JOINT_COUNT; ++j) {
        const std::uint8_t * m = buffer.data() + CMD_MOTOR_OFFSET + j * CMD_MOTOR_STRIDE;
        const std::uint8_t mode = m[0];
        servo += mode == fw::MOTOR_MODE_SERVO;
        zero += mode == 0;
        commanded[j] = get<float>(m + 1);
        const float tau = get<std::int16_t>(m + 9) / 256.0f;
        kp = get<std::uint16_t>(m + 11) / 32.0f;
        const float kd = get<std::uint16_t>(m + 13) / 16.0f;
        for (Stats * s : {&window, &total}) {
          s->kp_max = std::max(s->kp_max, kp);
          s->kd_max = std::max(s->kd_max, kd);
          s->tau_max = std::max(s->tau_max, std::abs(tau));
          if (mode == fw::MOTOR_MODE_SERVO) {
            s->q_min[j % 3] = std::min(s->q_min[j % 3], commanded[j]);
            s->q_max[j % 3] = std::max(s->q_max[j % 3], commanded[j]);
          }
        }
      }
      if (servo == fw::JOINT_COUNT) {
        ++window.active;
        ++total.active;
        target = commanded;
        tracking = kp > 0.0f;
        last_active = Clock::now();
      } else if (zero == fw::JOINT_COUNT) {
        ++window.idle;
        ++total.idle;
      } else {
        ++window.other;
        ++total.other;
      }
    }

    // Простейший отклик: без свежей активной команды суставы стоят, с ней — идут к цели.
    const bool fresh = tracking && Clock::now() - last_active < std::chrono::milliseconds(50);
    for (std::size_t j = 0; j < q.size(); ++j) {
      const float previous = q[j];
      if (fresh) {
        q[j] += (target[j] - q[j]) * 0.03f;
      }
      dq[j] = (q[j] - previous) / 0.002f;
    }

    // Кадр LowState: заголовок, IMU «стоит ровно», 12 суставов, tick, CRC.
    state.fill(0);
    state[0] = 0xfe;
    state[1] = 0xef;
    state[2] = 0xff;
    put<float>(&state[22], 1.0f);   // кватернион w
    put<float>(&state[58], 9.81f);  // ускорение z
    for (std::size_t j = 0; j < q.size(); ++j) {
      std::uint8_t * m = &state[MOTOR_OFFSET + j * MOTOR_STRIDE];
      m[0] = fw::MOTOR_MODE_SERVO;
      put<float>(m + 1, q[j]);
      put<float>(m + 5, dq[j]);
      put<float>(m + 13, q[j]);
      put<float>(m + 17, dq[j]);
    }
    put<std::uint32_t>(&state[TICK_OFFSET], ++tick);
    put<std::uint32_t>(&state[STATE_CRC_OFFSET], fw::crc32_words(state.data(), 200));
    sendto(fd, state.data(), state.size(), 0, reinterpret_cast<const sockaddr *>(&driver), sizeof(driver));

    if (Clock::now() >= next_report) {
      next_report += std::chrono::seconds(1);
      std::printf(
        "rx %4llu active %4llu idle %4llu other %llu bad %llu/%llu | kp<=%.1f kd<=%.2f |tau|<=%.2f | "
        "hip %+.2f..%+.2f thigh %+.2f..%+.2f calf %+.2f..%+.2f | q0 %+.2f %+.2f %+.2f\n",
        static_cast<unsigned long long>(window.received), static_cast<unsigned long long>(window.active),
        static_cast<unsigned long long>(window.idle), static_cast<unsigned long long>(window.other),
        static_cast<unsigned long long>(window.bad_size), static_cast<unsigned long long>(window.bad_crc),
        window.kp_max, window.kd_max, window.tau_max,
        window.q_min[0], window.q_max[0], window.q_min[1], window.q_max[1], window.q_min[2], window.q_max[2],
        q[0], q[1], q[2]);
      std::fflush(stdout);
      window.reset_window();
    }
    next += period;
    std::this_thread::sleep_until(next);
  }
  close(fd);

  const bool ok = total.bad_size == 0 && total.bad_crc == 0 && total.active >= static_cast<std::uint64_t>(min_active);
  std::printf(
    "TOTAL rx %llu active %llu idle %llu other %llu bad_size %llu bad_crc %llu kp<=%.1f kd<=%.2f |tau|<=%.2f -> %s\n",
    static_cast<unsigned long long>(total.received), static_cast<unsigned long long>(total.active),
    static_cast<unsigned long long>(total.idle), static_cast<unsigned long long>(total.other),
    static_cast<unsigned long long>(total.bad_size), static_cast<unsigned long long>(total.bad_crc),
    total.kp_max, total.kd_max, total.tau_max, ok ? "BENCH OK" : "BENCH FAILED");
  return ok ? 0 : 1;
}
