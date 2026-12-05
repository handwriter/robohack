#pragma once

// Штатная защита Unitree Go1 SDK (коммит 4539a6c, ветка go1) — те же Safety::PositionLimit и
// Safety::PowerProtect, которые форк FreeDog вызывает через модуль robot_interface.

#include "lowlevel_session.hpp"

#include "unitree_legged_sdk/comm.h"
#include "unitree_legged_sdk/safety.h"

namespace go1_hardware
{

class UnitreeSafetyBackend : public SafetyBackend
{
public:
  UnitreeSafetyBackend()
  : safety_(UNITREE_LEGGED_SDK::LeggedType::Go1) {}

  int apply(freedog::LowCommand & command, const StateSnapshot & state, int power_factor) override
  {
    UNITREE_LEGGED_SDK::LowCmd native{};
    native.head = {0xfe, 0xef};
    native.levelFlag = UNITREE_LEGGED_SDK::LOWLEVEL;
    native.bandWidth = command.band_width;
    for (std::size_t index = 0; index < freedog::MOTOR_COUNT; ++index) {
      const auto & source = command.motors[index];
      auto & target = native.motorCmd[index];
      target.mode = source.mode;
      target.q = source.q;
      target.dq = source.dq;
      target.tau = source.tau;
      target.Kp = source.kp;
      target.Kd = source.kd;
    }

    UNITREE_LEGGED_SDK::LowState feedback{};
    feedback.head = {0xfe, 0xef};
    feedback.levelFlag = UNITREE_LEGGED_SDK::LOWLEVEL;
    feedback.tick = state.tick;
    for (std::size_t index = 0; index < freedog::JOINT_COUNT; ++index) {
      feedback.motorState[index].q = state.joints[index].q;
      feedback.motorState[index].dq = state.joints[index].dq;
      feedback.motorState[index].tauEst = state.joints[index].tau_est;
    }

    safety_.PositionLimit(native);
    const int result = safety_.PowerProtect(native, feedback, power_factor);

    for (std::size_t index = 0; index < freedog::MOTOR_COUNT; ++index) {
      const auto & source = native.motorCmd[index];
      auto & target = command.motors[index];
      target.mode = source.mode;
      target.q = source.q;
      target.dq = source.dq;
      target.tau = source.tau;
      target.kp = source.Kp;
      target.kd = source.Kd;
    }
    return result;
  }

private:
  UNITREE_LEGGED_SDK::Safety safety_;
};

}  // namespace go1_hardware
