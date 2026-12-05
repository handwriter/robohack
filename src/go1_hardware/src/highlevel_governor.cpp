#include "highlevel_governor.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace go1_hardware
{
namespace
{

double approach(double value, double target, double max_step)
{
  return value + std::clamp(target - value, -max_step, max_step);
}

bool is_zero(const VelocityCommand & command)
{
  return command.forward == 0.0 && command.lateral == 0.0 && command.yaw_rate == 0.0;
}

bool is_still(const VelocityCommand & velocity)
{
  return std::abs(velocity.forward) < 1e-3 && std::abs(velocity.lateral) < 1e-3 &&
         std::abs(velocity.yaw_rate) < 1e-3;
}

}  // namespace

const char * phase_name(GovernorPhase phase)
{
  switch (phase) {
    case GovernorPhase::Neutral: return "neutral";
    case GovernorPhase::Walking: return "walking";
    case GovernorPhase::Settling: return "settling";
    case GovernorPhase::Standing: return "standing";
    case GovernorPhase::LyingDown: return "lying_down";
    case GovernorPhase::StandingUp: return "standing_up";
  }
  return "unknown";
}

HighLevelGovernor::HighLevelGovernor(GovernorLimits limits)
: limits_(limits)
{
  const double values[] = {
    limits.max_forward, limits.max_backward, limits.max_lateral, limits.max_yaw_rate,
    limits.linear_accel, limits.yaw_accel, limits.command_timeout};
  for (const double value : values) {
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::invalid_argument("governor limits must be finite and positive");
    }
  }
  if (!(limits.deadband >= 0.0) || !(limits.settle_time >= 0.0) || !(limits.stand_up_time >= 0.0)) {
    throw std::invalid_argument("governor times and deadband must be non-negative");
  }
}

void HighLevelGovernor::set_command(const VelocityCommand & command, double now)
{
  if (!std::isfinite(command.forward) || !std::isfinite(command.lateral) ||
    !std::isfinite(command.yaw_rate))
  {
    return;
  }
  command_ = command;
  command_time_ = now;
  has_command_ = true;
}

void HighLevelGovernor::stop()
{
  stopped_ = true;
}

void HighLevelGovernor::resume()
{
  stopped_ = false;
  has_command_ = false;  // после снятия остановки нужна новая команда
}

bool HighLevelGovernor::stand_down(double now)
{
  if (phase_ != GovernorPhase::Neutral && phase_ != GovernorPhase::Standing) {
    return false;
  }
  phase_ = GovernorPhase::LyingDown;
  phase_since_ = now;
  velocity_ = {};
  has_command_ = false;
  return true;
}

bool HighLevelGovernor::stand_up(double now)
{
  if (phase_ != GovernorPhase::LyingDown) {
    return false;
  }
  phase_ = GovernorPhase::StandingUp;
  phase_since_ = now;
  has_command_ = false;
  return true;
}

VelocityCommand HighLevelGovernor::limited(const VelocityCommand & command) const
{
  VelocityCommand result{
    std::clamp(command.forward, -limits_.max_backward, limits_.max_forward),
    std::clamp(command.lateral, -limits_.max_lateral, limits_.max_lateral),
    std::clamp(command.yaw_rate, -limits_.max_yaw_rate, limits_.max_yaw_rate)};
  if (std::abs(result.forward) < limits_.deadband &&
    std::abs(result.lateral) < limits_.deadband &&
    std::abs(result.yaw_rate) < limits_.deadband)
  {
    result = {};
  }
  return result;
}

freedog::HighCommand HighLevelGovernor::step(double now)
{
  const double dt = has_step_ ? std::clamp(now - last_step_, 0.0, 0.05) : 0.0;
  has_step_ = true;
  last_step_ = now;

  freedog::HighCommand command;
  if (phase_ == GovernorPhase::LyingDown) {
    velocity_ = {};
    command.mode = freedog::HighMode::StandDown;
    return command;
  }
  if (phase_ == GovernorPhase::StandingUp) {
    velocity_ = {};
    if (now - phase_since_ < limits_.stand_up_time) {
      command.mode = freedog::HighMode::StandUp;
      return command;
    }
    phase_ = GovernorPhase::Standing;
    phase_since_ = now;
  }

  const bool fresh = has_command_ && !stopped_ && now >= command_time_ &&
    now - command_time_ <= limits_.command_timeout;
  const VelocityCommand target = fresh ? limited(command_) : VelocityCommand{};

  velocity_.forward = approach(velocity_.forward, target.forward, limits_.linear_accel * dt);
  velocity_.lateral = approach(velocity_.lateral, target.lateral, limits_.linear_accel * dt);
  velocity_.yaw_rate = approach(velocity_.yaw_rate, target.yaw_rate, limits_.yaw_accel * dt);

  if (!is_zero(target)) {
    phase_ = GovernorPhase::Walking;
    phase_since_ = now;
  } else if (phase_ == GovernorPhase::Walking && is_still(velocity_)) {
    velocity_ = {};
    phase_ = GovernorPhase::Settling;
    phase_since_ = now;
  }
  if (phase_ == GovernorPhase::Settling && now - phase_since_ >= limits_.settle_time) {
    phase_ = GovernorPhase::Standing;
    phase_since_ = now;
  }

  switch (phase_) {
    case GovernorPhase::Walking:
    case GovernorPhase::Settling:
      command.mode = freedog::HighMode::VelWalk;
      command.gait = freedog::GaitType::Trot;
      command.velocity = {
        static_cast<float>(velocity_.forward), static_cast<float>(velocity_.lateral)};
      command.yaw_speed = static_cast<float>(velocity_.yaw_rate);
      break;
    case GovernorPhase::Standing:
      command.mode = freedog::HighMode::ForceStand;
      break;
    default:
      command.mode = freedog::HighMode::Idle;
      break;
  }
  return command;
}

}  // namespace go1_hardware
