// Проверка логики драйвера штатной походки без ROS и сети.
// g++ -std=c++17 -I src src/freedog_wire.cpp src/highlevel_governor.cpp test/highlevel_governor_test.cpp

#include "highlevel_governor.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>

using go1_hardware::GovernorLimits;
using go1_hardware::GovernorPhase;
using go1_hardware::HighLevelGovernor;
using go1_hardware::VelocityCommand;
using go1_hardware::freedog::GaitType;
using go1_hardware::freedog::HighCommand;
using go1_hardware::freedog::HighMode;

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

bool near(double left, double right, double tolerance = 1e-6)
{
  return std::abs(left - right) < tolerance;
}

// Шаги по 2 мс, как на 500 Гц. Команда повторяется каждые 20 мс, пока задана.
HighCommand run(HighLevelGovernor & governor, double & now, double seconds,
  const VelocityCommand * command = nullptr)
{
  HighCommand last;
  const int steps = static_cast<int>(std::lround(seconds / 0.002));
  for (int index = 0; index < steps; ++index) {
    now += 0.002;
    if (command && index % 10 == 0) {
      governor.set_command(*command, now);
    }
    last = governor.step(now);
  }
  return last;
}

}  // namespace

int main()
{
  GovernorLimits limits;
  double now = 100.0;

  {
    HighLevelGovernor governor(limits);
    auto command = run(governor, now, 0.5);
    check(command.mode == HighMode::Idle && governor.phase() == GovernorPhase::Neutral,
      "without commands the driver keeps the default stand");

    const VelocityCommand forward{0.4, 0.0, 0.0};
    command = run(governor, now, 0.1, &forward);
    check(command.mode == HighMode::VelWalk && command.gait == GaitType::Trot, "walk starts");
    check(command.velocity[0] > 0.05f && command.velocity[0] < 0.2f, "forward speed ramps up");
    command = run(governor, now, 1.0, &forward);
    check(near(command.velocity[0], 0.4, 1e-4), "forward speed reaches the command");

    command = run(governor, now, 0.31);
    check(command.mode == HighMode::VelWalk && command.velocity[0] < 0.4f,
      "stale command starts braking inside the gait");
    command = run(governor, now, 0.5);
    check(command.mode == HighMode::VelWalk && command.velocity[0] == 0.0f &&
      governor.phase() == GovernorPhase::Settling, "robot settles with zero speed");
    command = run(governor, now, 1.1);
    check(command.mode == HighMode::ForceStand && governor.phase() == GovernorPhase::Standing,
      "after settling the robot stands");
  }

  {
    HighLevelGovernor governor(limits);
    const VelocityCommand too_fast{2.0, -1.0, 3.0};
    auto command = run(governor, now, 2.0, &too_fast);
    check(near(command.velocity[0], 0.6, 1e-4) && near(command.velocity[1], -0.2, 1e-4) &&
      near(command.yaw_speed, 0.6, 1e-4), "velocity limits");
    const VelocityCommand backward{-1.0, 0.0, 0.0};
    command = run(governor, now, 2.0, &backward);
    check(near(command.velocity[0], -0.3, 1e-4), "backward limit");
    const VelocityCommand tiny{0.01, 0.0, -0.01};
    run(governor, now, 3.0, &tiny);
    check(governor.phase() == GovernorPhase::Standing, "commands inside the deadband stop the robot");
    const VelocityCommand nan{std::nan(""), 0.0, 0.0};
    run(governor, now, 0.5, &nan);
    check(governor.phase() == GovernorPhase::Standing, "non-finite command is ignored");
  }

  {
    HighLevelGovernor governor(limits);
    const VelocityCommand turn{0.0, 0.0, 0.5};
    run(governor, now, 1.0, &turn);
    governor.stop();
    auto command = run(governor, now, 2.0, &turn);
    check(command.mode == HighMode::ForceStand && governor.stopped(), "stop latch ignores commands");
    governor.resume();
    command = run(governor, now, 0.1);
    check(command.mode == HighMode::ForceStand, "resume needs a new command");
    command = run(governor, now, 0.5, &turn);
    check(command.mode == HighMode::VelWalk && command.yaw_speed > 0.4f, "walk after resume");
  }

  {
    HighLevelGovernor governor(limits);
    const VelocityCommand forward{0.3, 0.0, 0.0};
    run(governor, now, 0.5, &forward);
    check(!governor.stand_down(now), "cannot lie down while walking");
    run(governor, now, 2.5);
    check(governor.stand_down(now), "can lie down from the stand");
    auto command = run(governor, now, 1.0, &forward);
    check(command.mode == HighMode::StandDown && command.velocity[0] == 0.0f,
      "lying robot ignores velocity commands");
    check(governor.stand_up(now), "stand up from lying");
    command = run(governor, now, 1.0);
    check(command.mode == HighMode::StandUp, "standing up");
    command = run(governor, now, 1.1);
    check(command.mode == HighMode::ForceStand && governor.phase() == GovernorPhase::Standing,
      "stand after standing up");
    check(!governor.stand_up(now), "stand up only from lying");
  }

  if (failures == 0) {
    std::printf("highlevel_governor_test: all checks passed\n");
    return EXIT_SUCCESS;
  }
  std::printf("highlevel_governor_test: %d failures\n", failures);
  return EXIT_FAILURE;
}
