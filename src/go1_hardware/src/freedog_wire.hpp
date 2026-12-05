#pragma once

// Кодирование UDP-пакетов Go1 по форку FreeDog без зависимостей от ROS и Unitree SDK.
// Источник форматов: ucl/common.py, ucl/highCmd.py, ucl/highState.py, ucl/unitree_safety.py
// (Urika000/free-dog-unitree-safety, b91bb9d). Модуль собирается и тестируется отдельно.

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>

namespace go1_hardware::freedog
{

// ---------- CRC ----------

// CRC-32 как crc32_core в Unitree SDK и genCrc во FreeDog: полином 0x04C11DB7,
// начальное значение 0xFFFFFFFF, без отражения, слова читаются little-endian, биты от старшего.
inline std::uint32_t crc32_words(const std::uint8_t * data, std::size_t words)
{
  std::uint32_t crc = 0xffffffffu;
  for (std::size_t index = 0; index < words; ++index) {
    const std::uint8_t * word_bytes = data + 4 * index;
    const std::uint32_t word = std::uint32_t{word_bytes[0]} |
      (std::uint32_t{word_bytes[1]} << 8) |
      (std::uint32_t{word_bytes[2]} << 16) |
      (std::uint32_t{word_bytes[3]} << 24);
    for (int bit = 31; bit >= 0; --bit) {
      const bool top = (crc & 0x80000000u) != 0;
      crc <<= 1;
      if (top != (((word >> bit) & 1u) != 0)) {
        crc ^= 0x04c11db7u;
      }
    }
  }
  return crc;
}

// encryptCrc из FreeDog: XOR с 0xEDCAB9DE и циклический сдвиг байтов.
// Результат записывается в пакет как little-endian uint32.
constexpr std::uint32_t encrypt_crc(std::uint32_t crc)
{
  const std::uint32_t value = crc ^ 0xedcab9deu;
  return (value >> 8) | (value << 24);
}

// ---------- HighCmd (штатная походка, 192.168.123.161:8082) ----------

constexpr std::size_t HIGH_CMD_SIZE = 129;
constexpr std::size_t HIGH_STATE_SIZE = 1087;

enum class HighMode : std::uint8_t
{
  Idle = 0,
  ForceStand = 1,
  VelWalk = 2,
  PosWalk = 3,
  Path = 4,
  StandDown = 5,
  StandUp = 6,
  Damping = 7,
  Recovery = 8,
};

enum class GaitType : std::uint8_t
{
  Idle = 0,
  Trot = 1,
  TrotRunning = 2,
  ClimbStair = 3,
  TrotObstacle = 4,
};

struct HighCommand
{
  HighMode mode = HighMode::Idle;
  GaitType gait = GaitType::Idle;
  std::uint8_t speed_level = 0;
  float foot_raise_height = 0.0f;
  float body_height = 0.0f;
  std::array<float, 2> position{};
  std::array<float, 3> euler{};
  std::array<float, 2> velocity{};  // x вперёд, y влево, м/с, в системе корпуса
  float yaw_speed = 0.0f;           // рад/с, против часовой стрелки
};

using HighCmdPacket = std::array<std::uint8_t, HIGH_CMD_SIZE>;

// Пакет совпадает побайтно с highCmd.buildCmd() FreeDog (encrypt=False).
HighCmdPacket encode_high_command(const HighCommand & command);

struct MotorStateFrame
{
  std::uint8_t mode = 0;
  float q = 0.0f;
  float dq = 0.0f;
  float ddq = 0.0f;
  float tau_est = 0.0f;
  std::int8_t temperature = 0;
};

struct HighStateFrame
{
  std::uint8_t level_flag = 0;
  std::array<float, 4> quaternion{};  // w, x, y, z
  std::array<float, 3> gyroscope{};
  std::array<float, 3> accelerometer{};
  std::array<float, 3> rpy{};
  std::int8_t imu_temperature = 0;
  std::array<MotorStateFrame, 20> motors{};
  std::uint8_t battery_soc = 0;
  std::array<std::int16_t, 4> foot_force{};
  std::array<std::int16_t, 4> foot_force_est{};
  std::uint8_t mode = 0;
  float progress = 0.0f;
  std::uint8_t gait = 0;
  float foot_raise_height = 0.0f;
  std::array<float, 3> position{};
  float body_height = 0.0f;
  std::array<float, 3> velocity{};
  float yaw_speed = 0.0f;
  std::array<float, 4> range_obstacle{};
  std::array<std::array<float, 3>, 4> foot_position{};
  std::array<std::array<float, 3>, 4> foot_speed{};
};

enum class DecodeError
{
  None,
  Size,
  Header,
  Crc,
  NonFinite,
};

// Разбор 1087-байтного HighState. Смещения полей с 835 байта совпадают с FreeDog.
// Состояния моторов идут шагом 38 байт, как в структуре HighState Unitree SDK 3.8
// (во FreeDog этот участок помечен как неточный); сверить на первом живом кадре.
std::optional<HighStateFrame> decode_high_state(
  const std::uint8_t * data, std::size_t size, bool verify_crc, DecodeError * error = nullptr);

// ---------- LowCmd (низкий уровень, 192.168.123.10:8007) ----------

constexpr std::size_t LOW_CMD_SIZE = 614;
constexpr std::size_t MOTOR_COUNT = 20;
constexpr std::size_t JOINT_COUNT = 12;
constexpr std::uint8_t MOTOR_MODE_SERVO = 0x0a;
constexpr float POS_STOP_F = 2.146e9f;
constexpr float VEL_STOP_F = 16000.0f;

struct MotorCommand
{
  std::uint8_t mode = 0;
  float q = 0.0f;
  float dq = 0.0f;
  float tau = 0.0f;
  float kp = 0.0f;
  float kd = 0.0f;
};

struct LowCommand
{
  std::uint8_t level_flag = 0xff;
  std::uint16_t band_width = 0xc03a;
  std::array<MotorCommand, MOTOR_COUNT> motors{};
};

using LowCmdPacket = std::array<std::uint8_t, LOW_CMD_SIZE>;

// Кадр, который FreeDog request_telemetry() отправляет при старте: все поля нулевые, mode=0.
LowCommand startup_low_command();

// Возвращает пакет, совпадающий с encode_native_command() FreeDog, или nullopt,
// если значения не помещаются в проводной формат (tau*256 в int16, Kp*32 и Kd*16 в uint16).
std::optional<LowCmdPacket> encode_low_command(const LowCommand & command);

}  // namespace go1_hardware::freedog
