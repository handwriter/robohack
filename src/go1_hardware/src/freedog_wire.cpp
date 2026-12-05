#include "freedog_wire.hpp"

#include <cmath>
#include <limits>

namespace go1_hardware::freedog
{
namespace
{

void put_u16(std::uint8_t * out, std::uint16_t value)
{
  out[0] = static_cast<std::uint8_t>(value);
  out[1] = static_cast<std::uint8_t>(value >> 8);
}

void put_u32(std::uint8_t * out, std::uint32_t value)
{
  for (int index = 0; index < 4; ++index) {
    out[index] = static_cast<std::uint8_t>(value >> (8 * index));
  }
}

void put_f32(std::uint8_t * out, float value)
{
  static_assert(sizeof(float) == sizeof(std::uint32_t));
  std::uint32_t bits;
  std::memcpy(&bits, &value, sizeof(bits));
  put_u32(out, bits);
}

std::uint32_t get_u32(const std::uint8_t * in)
{
  return std::uint32_t{in[0]} | (std::uint32_t{in[1]} << 8) |
         (std::uint32_t{in[2]} << 16) | (std::uint32_t{in[3]} << 24);
}

std::int16_t get_i16(const std::uint8_t * in)
{
  const auto bits = static_cast<std::uint16_t>(in[0] | (in[1] << 8));
  std::int16_t value;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

float get_f32(const std::uint8_t * in)
{
  const auto bits = get_u32(in);
  float value;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

template<std::size_t Size>
void get_f32s(const std::uint8_t * in, std::array<float, Size> & values)
{
  for (std::size_t index = 0; index < Size; ++index) {
    values[index] = get_f32(in + 4 * index);
  }
}

template<std::size_t Size>
bool all_finite(const std::array<float, Size> & values)
{
  for (const auto value : values) {
    if (!std::isfinite(value)) {
      return false;
    }
  }
  return true;
}

// Смещения HighState (Unitree SDK 3.8, упакованная структура, 1087 байт).
constexpr std::size_t HS_IMU = 22;
constexpr std::size_t HS_MOTORS = 75;
constexpr std::size_t HS_MOTOR_STRIDE = 38;
constexpr std::size_t HS_BMS = 835;
constexpr std::size_t HS_FOOT_FORCE = 869;
constexpr std::size_t HS_FOOT_FORCE_EST = 877;
constexpr std::size_t HS_MODE = 885;
constexpr std::size_t HS_PROGRESS = 886;
constexpr std::size_t HS_GAIT = 890;
constexpr std::size_t HS_FOOT_RAISE = 891;
constexpr std::size_t HS_POSITION = 895;
constexpr std::size_t HS_BODY_HEIGHT = 907;
constexpr std::size_t HS_VELOCITY = 911;
constexpr std::size_t HS_YAW_SPEED = 923;
constexpr std::size_t HS_RANGE_OBSTACLE = 927;
constexpr std::size_t HS_FOOT_POSITION = 943;
constexpr std::size_t HS_FOOT_SPEED = 991;
constexpr std::size_t HS_CRC = 1083;
constexpr std::size_t HS_CRC_WORDS = HIGH_STATE_SIZE / 4 - 1;

// Смещения LowCmd на проводе FreeDog: заголовок 22 байта, 20 моторов по 27 байт.
constexpr std::size_t LC_MOTORS = 22;
constexpr std::size_t LC_MOTOR_STRIDE = 27;
constexpr std::size_t LC_CRC = LOW_CMD_SIZE - 4;
constexpr std::size_t LC_CRC_WORDS = LOW_CMD_SIZE / 4 - 1;

bool set_error(DecodeError * error, DecodeError value)
{
  if (error) {
    *error = value;
  }
  return false;
}

}  // namespace

HighCmdPacket encode_high_command(const HighCommand & command)
{
  HighCmdPacket packet{};
  packet[0] = 0xfe;
  packet[1] = 0xef;
  // levelFlag 0x00 (высокий уровень), SN, version и bandWidth нулевые, как во FreeDog.
  packet[22] = static_cast<std::uint8_t>(command.mode);
  packet[23] = static_cast<std::uint8_t>(command.gait);
  packet[24] = command.speed_level;
  put_f32(&packet[25], command.foot_raise_height);
  put_f32(&packet[29], command.body_height);
  put_f32(&packet[33], command.position[0]);
  put_f32(&packet[37], command.position[1]);
  put_f32(&packet[41], command.euler[0]);
  put_f32(&packet[45], command.euler[1]);
  put_f32(&packet[49], command.euler[2]);
  put_f32(&packet[53], command.velocity[0]);
  put_f32(&packet[57], command.velocity[1]);
  put_f32(&packet[61], command.yaw_speed);
  // bms, led, wirelessRemote и reserve остаются нулями.
  put_u32(&packet[HIGH_CMD_SIZE - 4], crc32_words(packet.data(), HIGH_CMD_SIZE / 4 - 1));
  return packet;
}

std::optional<HighStateFrame> decode_high_state(
  const std::uint8_t * data, std::size_t size, bool verify_crc, DecodeError * error)
{
  set_error(error, DecodeError::None);
  if (size != HIGH_STATE_SIZE) {
    set_error(error, DecodeError::Size);
    return std::nullopt;
  }
  if (data[0] != 0xfe || data[1] != 0xef) {
    set_error(error, DecodeError::Header);
    return std::nullopt;
  }
  if (verify_crc && crc32_words(data, HS_CRC_WORDS) != get_u32(data + HS_CRC)) {
    set_error(error, DecodeError::Crc);
    return std::nullopt;
  }

  HighStateFrame state;
  state.level_flag = data[2];
  get_f32s(data + HS_IMU, state.quaternion);
  get_f32s(data + HS_IMU + 16, state.gyroscope);
  get_f32s(data + HS_IMU + 28, state.accelerometer);
  get_f32s(data + HS_IMU + 40, state.rpy);
  state.imu_temperature = static_cast<std::int8_t>(data[HS_IMU + 52]);
  for (std::size_t index = 0; index < state.motors.size(); ++index) {
    const std::uint8_t * motor = data + HS_MOTORS + index * HS_MOTOR_STRIDE;
    auto & out = state.motors[index];
    out.mode = motor[0];
    out.q = get_f32(motor + 1);
    out.dq = get_f32(motor + 5);
    out.ddq = get_f32(motor + 9);
    out.tau_est = get_f32(motor + 13);
    out.temperature = static_cast<std::int8_t>(motor[29]);
  }
  state.battery_soc = data[HS_BMS + 3];
  for (std::size_t index = 0; index < 4; ++index) {
    state.foot_force[index] = get_i16(data + HS_FOOT_FORCE + 2 * index);
    state.foot_force_est[index] = get_i16(data + HS_FOOT_FORCE_EST + 2 * index);
  }
  state.mode = data[HS_MODE];
  state.progress = get_f32(data + HS_PROGRESS);
  state.gait = data[HS_GAIT];
  state.foot_raise_height = get_f32(data + HS_FOOT_RAISE);
  get_f32s(data + HS_POSITION, state.position);
  state.body_height = get_f32(data + HS_BODY_HEIGHT);
  get_f32s(data + HS_VELOCITY, state.velocity);
  state.yaw_speed = get_f32(data + HS_YAW_SPEED);
  get_f32s(data + HS_RANGE_OBSTACLE, state.range_obstacle);
  for (std::size_t foot = 0; foot < 4; ++foot) {
    get_f32s(data + HS_FOOT_POSITION + 12 * foot, state.foot_position[foot]);
    get_f32s(data + HS_FOOT_SPEED + 12 * foot, state.foot_speed[foot]);
  }

  bool finite = all_finite(state.quaternion) && all_finite(state.gyroscope) &&
    all_finite(state.accelerometer) && all_finite(state.rpy) &&
    all_finite(state.position) && all_finite(state.velocity) && std::isfinite(state.yaw_speed);
  for (std::size_t index = 0; index < JOINT_COUNT && finite; ++index) {
    finite = std::isfinite(state.motors[index].q) && std::isfinite(state.motors[index].dq);
  }
  if (!finite) {
    set_error(error, DecodeError::NonFinite);
    return std::nullopt;
  }
  return state;
}

LowCommand startup_low_command()
{
  return LowCommand{};
}

std::optional<LowCmdPacket> encode_low_command(const LowCommand & command)
{
  LowCmdPacket packet{};
  packet[0] = 0xfe;
  packet[1] = 0xef;
  packet[2] = command.level_flag;
  // frameReserve, SN и version нулевые.
  put_u16(&packet[20], command.band_width);
  for (std::size_t index = 0; index < MOTOR_COUNT; ++index) {
    const auto & motor = command.motors[index];
    if (!std::isfinite(motor.q) || !std::isfinite(motor.dq) || !std::isfinite(motor.tau) ||
      !std::isfinite(motor.kp) || !std::isfinite(motor.kd) || motor.kp < 0 || motor.kd < 0)
    {
      return std::nullopt;
    }
    // Как _fixed_point во FreeDog: умножение в double и отбрасывание дробной части.
    const double tau = std::trunc(static_cast<double>(motor.tau) * 256.0);
    const double kp = std::trunc(static_cast<double>(motor.kp) * 32.0);
    const double kd = std::trunc(static_cast<double>(motor.kd) * 16.0);
    if (tau < -32768.0 || tau > 32767.0 || kp > 65535.0 || kd > 65535.0) {
      return std::nullopt;
    }
    std::uint8_t * out = &packet[LC_MOTORS + index * LC_MOTOR_STRIDE];
    out[0] = motor.mode;
    put_f32(out + 1, motor.q);
    put_f32(out + 5, motor.dq);
    put_u16(out + 9, static_cast<std::uint16_t>(static_cast<std::int16_t>(tau)));
    put_u16(out + 11, static_cast<std::uint16_t>(kp));
    put_u16(out + 13, static_cast<std::uint16_t>(kd));
    // Три резервных uint32 остаются нулями.
  }
  // bms, wirelessRemote и reserve нулевые.
  put_u32(&packet[LC_CRC], encrypt_crc(crc32_words(packet.data(), LC_CRC_WORDS)));
  return packet;
}

}  // namespace go1_hardware::freedog
