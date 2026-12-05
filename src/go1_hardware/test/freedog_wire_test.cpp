// Побайтная сверка C++ кодирования пакетов с эталонами из форка FreeDog.
// Не требует ROS: g++ -std=c++17 -I src -I test src/freedog_wire.cpp test/freedog_wire_test.cpp

#include "freedog_wire.hpp"
#include "freedog_wire_vectors.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>

using namespace go1_hardware::freedog;

namespace
{

int failures = 0;

void check(bool condition, const char * what)
{
  if (!condition) {
    std::printf("FAIL: %s\n", what);
    ++failures;
  }
}

template<std::size_t Size>
bool same(const std::array<std::uint8_t, Size> & left, const std::array<std::uint8_t, Size> & right)
{
  for (std::size_t index = 0; index < Size; ++index) {
    if (left[index] != right[index]) {
      std::printf("  first difference at byte %u: %02x != %02x\n",
        static_cast<unsigned>(index), left[index], right[index]);
      return false;
    }
  }
  return true;
}

bool near(float left, float right)
{
  return std::fabs(left - right) < 1e-6f;
}

LowCommand servo_command()
{
  LowCommand command;
  for (std::size_t index = 0; index < JOINT_COUNT; ++index) {
    const auto * values = freedog_vectors::LOW_SERVO[index];
    auto & motor = command.motors[index];
    motor.mode = static_cast<std::uint8_t>(values[0]);
    motor.q = static_cast<float>(values[1]);
    motor.dq = static_cast<float>(values[2]);
    motor.tau = static_cast<float>(values[3]);
    motor.kp = static_cast<float>(values[4]);
    motor.kd = static_cast<float>(values[5]);
  }
  for (std::size_t index = JOINT_COUNT; index < MOTOR_COUNT; ++index) {
    command.motors[index].mode = MOTOR_MODE_SERVO;
    command.motors[index].q = POS_STOP_F;
    command.motors[index].dq = VEL_STOP_F;
  }
  return command;
}

}  // namespace

int main()
{
  using namespace freedog_vectors;

  check(same(encode_high_command(HIGH_COMMANDS[0]), HIGH_PACKET_0), "HighCmd idle");
  check(same(encode_high_command(HIGH_COMMANDS[1]), HIGH_PACKET_1), "HighCmd walk with all fields");
  check(same(encode_high_command(HIGH_COMMANDS[2]), HIGH_PACKET_2), "HighCmd force stand");
  check(same(encode_high_command(HIGH_COMMANDS[3]), HIGH_PACKET_3), "HighCmd backward turn");

  const auto startup = encode_low_command(startup_low_command());
  check(startup.has_value() && same(*startup, LOW_STARTUP_PACKET), "LowCmd startup frame");
  const auto servo = encode_low_command(servo_command());
  check(servo.has_value() && same(*servo, LOW_SERVO_PACKET), "LowCmd servo frame");

  auto bad = servo_command();
  bad.motors[0].tau = 200.0f;  // 200*256 не помещается в int16
  check(!encode_low_command(bad).has_value(), "LowCmd rejects tau outside int16");
  bad = servo_command();
  bad.motors[3].kp = -1.0f;
  check(!encode_low_command(bad).has_value(), "LowCmd rejects negative Kp");
  bad = servo_command();
  bad.motors[5].q = std::nanf("");
  check(!encode_low_command(bad).has_value(), "LowCmd rejects NaN");

  DecodeError error;
  const auto state = decode_high_state(HIGH_STATE_FRAME.data(), HIGH_STATE_FRAME.size(), true, &error);
  check(state.has_value() && error == DecodeError::None, "HighState decodes with CRC");
  if (state) {
    check(near(state->quaternion[0], 1.0f) && near(state->quaternion[3], 0.03f), "HighState quaternion");
    check(near(state->gyroscope[2], 0.3f), "HighState gyroscope");
    check(near(state->rpy[2], 1.2f) && state->imu_temperature == 35, "HighState rpy");
    check(near(state->motors[0].q, -1.0f) && near(state->motors[11].q, 0.1f), "HighState motor q");
    check(near(state->motors[5].tau_est, -0.25f) && state->motors[19].temperature == 49,
      "HighState motor stride 38");
    check(state->battery_soc == 87, "HighState battery");
    check(state->foot_force[3] == 40 && state->foot_force_est[0] == -1, "HighState foot force");
    check(state->mode == 2 && state->gait == 1 && near(state->progress, 0.5f), "HighState mode");
    check(near(state->position[0], 1.25f) && near(state->position[1], -0.75f), "HighState position");
    check(near(state->velocity[0], 0.4f) && near(state->yaw_speed, 0.15f), "HighState velocity");
    check(near(state->body_height, 0.28f) && near(state->range_obstacle[3], 0.9f), "HighState body");
    check(near(state->foot_position[3][0], 0.3f) && near(state->foot_speed[2][1], 0.02f),
      "HighState feet");
  }

  auto corrupted = HIGH_STATE_FRAME;
  corrupted[900] ^= 0x01;
  check(!decode_high_state(corrupted.data(), corrupted.size(), true, &error) &&
    error == DecodeError::Crc, "HighState rejects bad CRC");
  check(decode_high_state(corrupted.data(), corrupted.size(), false).has_value(),
    "HighState CRC check can be disabled");
  check(!decode_high_state(HIGH_STATE_FRAME.data(), 807, true, &error) &&
    error == DecodeError::Size, "HighState rejects wrong size");

  if (failures == 0) {
    std::printf("freedog_wire_test: all checks passed\n");
    return EXIT_SUCCESS;
  }
  std::printf("freedog_wire_test: %d failures\n", failures);
  return EXIT_FAILURE;
}
