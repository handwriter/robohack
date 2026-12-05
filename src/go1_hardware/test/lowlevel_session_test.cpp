// Проверка сеанса низкоуровневого управления с подменной защитой, без ROS, сети и Unitree SDK.
// g++ -std=c++17 -I src src/freedog_wire.cpp src/lowlevel_session.cpp test/lowlevel_session_test.cpp

#include "lowlevel_session.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>

using namespace go1_hardware;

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

struct FakeSafety : SafetyBackend
{
  int result = 1;
  int calls = 0;
  int last_factor = 0;
  std::uint32_t last_tick = 0;

  int apply(freedog::LowCommand & command, const StateSnapshot & state, int factor) override
  {
    ++calls;
    last_factor = factor;
    last_tick = state.tick;
    for (std::size_t index = 0; index < freedog::JOINT_COUNT; ++index) {
      // Похоже на PositionLimit: колено не глубже -2.721 рад.
      if (index % 3 == 2 && command.motors[index].q < -2.721f) {
        command.motors[index].q = -2.721f;
      }
    }
    if (result < 0) {
      for (std::size_t index = 0; index < freedog::JOINT_COUNT; ++index) {
        command.motors[index].mode = 0;
      }
    }
    return result;
  }
};

StateSnapshot state(std::uint32_t tick, double at)
{
  StateSnapshot snapshot;
  snapshot.tick = tick;
  snapshot.received_at = at;
  return snapshot;
}

JointTargets stand_targets()
{
  JointTargets targets;
  for (std::size_t index = 0; index < targets.size(); ++index) {
    targets[index].q = index % 3 == 0 ? 0.0f : (index % 3 == 1 ? 0.8f : -1.5f);
    targets[index].kp = 20.0f;
    targets[index].kd = 0.5f;
  }
  return targets;
}

std::uint8_t motor_mode(const freedog::LowCmdPacket & packet, std::size_t motor)
{
  return packet[22 + motor * 27];
}

float motor_q(const freedog::LowCmdPacket & packet, std::size_t motor)
{
  float value;
  std::memcpy(&value, &packet[22 + motor * 27 + 1], sizeof(value));
  return value;
}

}  // namespace

int main()
{
  {
    auto backend = std::make_unique<FakeSafety>();
    auto * safety = backend.get();
    LowLevelSession session(SessionConfig{}, std::move(backend));
    double now = 10.0;

    check(session.step(now).decision == Decision::None, "nothing is sent without state and command");
    session.on_command(stand_targets(), now);
    check(session.step(now).decision == Decision::None, "command alone sends nothing");

    session.on_state(state(100, now));
    auto output = session.step(now + 0.001);
    check(output.decision == Decision::Active && output.packet.has_value(), "fresh state and command");
    check(safety->calls == 1 && safety->last_factor == 9 && safety->last_tick == 100,
      "Unitree safety is applied with factor 9 to the fresh frame");
    if (output.packet) {
      check(motor_mode(*output.packet, 0) == 10 && std::abs(motor_q(*output.packet, 1) - 0.8f) < 1e-6f,
        "servo targets in the packet");
      check(motor_q(*output.packet, 15) == freedog::POS_STOP_F, "spare slots carry PosStopF");
    }

    for (int index = 0; index < 3; ++index) {
      check(session.step(now + 0.002 + index * 0.002).decision == Decision::Repeat,
        "repeat the checked packet while the tick is unchanged");
    }
    output = session.step(now + 0.009);
    check(output.decision == Decision::None, "no more than 3 repeats without a new tick");
    check(safety->calls == 1, "repeats do not call safety again");

    session.on_state(state(99, now + 0.010));
    check(session.counters().old_ticks == 1, "older tick is dropped");
    session.on_state(state(101, now + 0.010));
    session.on_command(stand_targets(), now + 0.010);
    check(session.step(now + 0.011).decision == Decision::Active, "new tick gives a new active packet");

    session.on_state(state(102, now + 0.012));
    check(session.step(now + 0.012 + 0.051).decision != Decision::Active, "stale command is not sent");

    session.on_command(stand_targets(), now + 0.100);
    check(session.step(now + 0.100).decision == Decision::None, "stale state blocks active packets");
  }

  {
    SessionConfig config;
    config.idle_frames = true;
    LowLevelSession session(config, std::make_unique<FakeSafety>());
    const auto output = session.step(1.0);
    const auto expected = freedog::encode_low_command(freedog::startup_low_command());
    check(output.decision == Decision::Idle && output.packet == expected,
      "idle frames are the FreeDog startup packet");
  }

  {
    LowLevelSession session(SessionConfig{}, std::make_unique<FakeSafety>());
    std::string reason;
    auto targets = stand_targets();
    targets[4].kp = 200.0f;
    check(!session.on_command(targets, 1.0, &reason), "Kp above the limit is rejected");
    targets = stand_targets();
    targets[7].kd = -0.1f;
    check(!session.on_command(targets, 1.0, &reason), "negative Kd is rejected");
    targets = stand_targets();
    targets[2].q = std::nanf("");
    check(!session.on_command(targets, 1.0, &reason), "NaN is rejected");
    targets = stand_targets();
    targets[0].tau = 30.0f;
    check(!session.on_command(targets, 1.0, &reason), "large feed-forward torque is rejected");
    check(session.counters().rejected_commands == 4, "rejections are counted");
  }

  {
    LowLevelSession session(SessionConfig{}, std::make_unique<FakeSafety>());
    auto targets = stand_targets();
    targets[2].q = -2.8f;  // глубже оболочки -2.6
    targets[3].q = 0.9f;   // hip шире 0.6
    session.on_state(state(5, 1.0));
    session.on_command(targets, 1.0);
    const auto output = session.step(1.001);
    check(output.packet && std::abs(motor_q(*output.packet, 2) + 2.6f) < 1e-6f &&
      std::abs(motor_q(*output.packet, 3) - 0.6f) < 1e-6f, "joint envelope clamps targets");
    check(session.counters().clamped_targets == 2, "clamps are counted");
  }

  {
    auto backend = std::make_unique<FakeSafety>();
    backend->result = -1;
    LowLevelSession session(SessionConfig{}, std::move(backend));
    session.on_state(state(0xffffffffu, 2.0));
    session.on_command(stand_targets(), 2.0);
    const auto output = session.step(2.001);
    check(output.decision == Decision::Trip && output.packet && motor_mode(*output.packet, 0) == 0 &&
      motor_mode(*output.packet, 11) == 0, "trip sends one mode 0 packet");
    check(session.tripped(), "trip latches");
    session.on_state(state(0, 2.002));  // переход tick через 2^32
    check(session.counters().states == 2, "tick wraps around");
    session.on_command(stand_targets(), 2.002);
    check(session.step(2.003).decision == Decision::None, "nothing is sent after the trip");
  }

  if (failures == 0) {
    std::printf("lowlevel_session_test: all checks passed\n");
    return EXIT_SUCCESS;
  }
  std::printf("lowlevel_session_test: %d failures\n", failures);
  return EXIT_FAILURE;
}
