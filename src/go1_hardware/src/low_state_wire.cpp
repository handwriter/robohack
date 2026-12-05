#include "low_state_wire.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>

namespace go1_hardware
{
namespace
{

// Wire layout and CRC from FreeDog ucl/lowState.py and ucl/unitree_safety.py.
constexpr std::array<std::uint8_t, 3> HEAD{0xfe, 0xef, 0xff};
constexpr std::array<std::uint8_t, 13> TRAILER{0xfe, 0xef};
constexpr std::size_t CRC_OFFSET = LOW_STATE_FRAME_SIZE - sizeof(std::uint32_t);
constexpr std::size_t CRC_DATA_SIZE = CRC_OFFSET / 4 * 4;

class Reader
{
public:
  explicit Reader(const std::uint8_t * next) : next_(next) {}

  template<typename T>
  void read(T & value)
  {
    std::uint32_t bits = 0;
    static_assert(sizeof(T) <= sizeof(bits));
    for (std::size_t index = 0; index < sizeof(T); ++index) {
      bits |= std::uint32_t{*next_++} << (8 * index);
    }

    // Narrow to the field width before copying its representation.
    if constexpr (sizeof(T) == 1) {
      copy(value, static_cast<std::uint8_t>(bits));
    } else if constexpr (sizeof(T) == 2) {
      copy(value, static_cast<std::uint16_t>(bits));
    } else {
      copy(value, bits);
    }
  }

  template<typename T, std::size_t Size>
  void read(std::array<T, Size> & values)
  {
    for (auto & value : values) {
      read(value);
    }
  }

  template<typename... Fields>
  void fields(Fields &... values)
  {
    (read(values), ...);
  }

private:
  template<typename T, typename Bits>
  static void copy(T & value, Bits bits)
  {
    static_assert(sizeof(T) == sizeof(Bits));
    std::memcpy(&value, &bits, sizeof(value));
  }

  const std::uint8_t * next_;
};

constexpr auto make_crc_table()
{
  std::array<std::uint32_t, 256> table{};
  for (std::uint32_t index = 0; index < table.size(); ++index) {
    auto crc = index << 24;
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc << 1) ^ ((crc & 0x80000000u) ? 0x04c11db7u : 0u);
    }
    table[index] = crc;
  }
  return table;
}

std::uint32_t wire_crc(const std::uint8_t * data)
{
  constexpr auto table = make_crc_table();
  std::uint32_t crc = 0xffffffffu;
  for (std::size_t offset = 0; offset < CRC_DATA_SIZE; offset += 4) {
    for (std::size_t byte = 4; byte > 0; --byte) {
      crc = (crc << 8) ^ table[(crc >> 24) ^ data[offset + byte - 1]];
    }
  }
  return crc;
}

template<typename Array>
bool all_finite(const Array & values)
{
  return std::all_of(values.begin(), values.end(), [](float value) {
    return std::isfinite(value);
  });
}

}  // namespace

std::optional<unitree_go::msg::LowState> decode_low_state(
  const std::uint8_t * data, std::size_t size)
{
  static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);
  if (size == LOW_STATE_MAX_DATAGRAM_SIZE &&
    std::equal(TRAILER.begin(), TRAILER.end(), data + LOW_STATE_FRAME_SIZE))
  {
    size = LOW_STATE_FRAME_SIZE;
  }
  if (size != LOW_STATE_FRAME_SIZE || !std::equal(HEAD.begin(), HEAD.end(), data)) {
    return std::nullopt;
  }
  std::uint32_t crc;
  Reader(data + CRC_OFFSET).read(crc);
  if (crc != wire_crc(data)) {
    return std::nullopt;
  }

  unitree_go::msg::LowState state;
  Reader reader(data);
  reader.fields(state.head, state.level_flag, state.frame_reserve, state.sn,
    state.version, state.bandwidth);
  auto & imu = state.imu_state;
  reader.fields(imu.quaternion, imu.gyroscope, imu.accelerometer, imu.rpy, imu.temperature);
  if (!all_finite(imu.quaternion) || !all_finite(imu.gyroscope) ||
    !all_finite(imu.accelerometer) || !all_finite(imu.rpy))
  {
    return std::nullopt;
  }
  for (auto & motor : state.motor_state) {
    std::int16_t ddq, torque, ddq_raw;
    reader.fields(motor.mode, motor.q, motor.dq, ddq, torque,
      motor.q_raw, motor.dq_raw, ddq_raw, motor.temperature, motor.reserve);
    if (!all_finite(std::array{motor.q, motor.dq, motor.q_raw, motor.dq_raw})) {
      return std::nullopt;
    }
    motor.ddq = ddq;
    motor.tau_est = torque / 256.0f;
    motor.ddq_raw = ddq_raw;
  }
  auto & bms = state.bms_state;
  reader.fields(bms.version_high, bms.version_low, bms.status, bms.soc,
    bms.current, bms.cycle, bms.bq_ntc, bms.mcu_ntc);
  std::array<std::uint8_t, 10> cells;
  reader.read(cells);
  std::transform(cells.begin(), cells.end(), bms.cell_vol.begin(), [](std::uint8_t value) {
    return static_cast<std::uint16_t>(value) * 32;
  });
  reader.fields(state.foot_force, state.foot_force_est, state.tick,
    state.wireless_remote, state.reserve, state.crc);
  return state;
}

}  // namespace go1_hardware
