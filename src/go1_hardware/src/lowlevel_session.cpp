#include "lowlevel_session.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace go1_hardware
{
namespace
{

bool is_newer_tick(std::uint32_t tick, std::uint32_t previous)
{
  const std::uint32_t delta = tick - previous;
  return delta != 0 && delta < 0x80000000u;
}

bool reject(std::string * reason, const char * text)
{
  if (reason) {
    *reason = text;
  }
  return false;
}

}  // namespace

const char * decision_name(Decision decision)
{
  switch (decision) {
    case Decision::None: return "none";
    case Decision::Active: return "active";
    case Decision::Repeat: return "repeat";
    case Decision::Idle: return "idle";
    case Decision::Trip: return "trip";
  }
  return "unknown";
}

LowLevelSession::LowLevelSession(SessionConfig config, std::unique_ptr<SafetyBackend> backend)
: config_(config), backend_(std::move(backend))
{
  if (!backend_) {
    throw std::invalid_argument("Unitree safety backend is required");
  }
  if (config.power_factor < 1 || config.power_factor > 10) {
    throw std::invalid_argument("power_factor must be an integer from 1 to 10");
  }
  if (!(config.state_timeout > 0.0) || !(config.command_timeout > 0.0) ||
    !std::isfinite(config.state_timeout) || !std::isfinite(config.command_timeout))
  {
    throw std::invalid_argument("timeouts must be finite and positive");
  }
  if (!(config.max_kp >= 0.0f) || !(config.max_kd >= 0.0f) || !(config.max_tau >= 0.0f) ||
    config.max_repeats < 0)
  {
    throw std::invalid_argument("command limits must be non-negative");
  }
}

void LowLevelSession::on_state(const StateSnapshot & state)
{
  if (state_ && !is_newer_tick(state.tick, state_->tick)) {
    ++counters_.old_ticks;
    return;
  }
  state_ = state;
  ++counters_.states;
}

bool LowLevelSession::on_command(const JointTargets & targets, double now, std::string * reason)
{
  for (const auto & target : targets) {
    const bool finite = std::isfinite(target.q) && std::isfinite(target.dq) &&
      std::isfinite(target.tau) && std::isfinite(target.kp) && std::isfinite(target.kd);
    if (!finite) {
      ++counters_.rejected_commands;
      return reject(reason, "non-finite target");
    }
    if (target.kp < 0.0f || target.kd < 0.0f) {
      ++counters_.rejected_commands;
      return reject(reason, "negative gain");
    }
    if (target.kp > config_.max_kp || target.kd > config_.max_kd ||
      std::abs(target.tau) > config_.max_tau)
    {
      ++counters_.rejected_commands;
      return reject(reason, "gain or feed-forward torque above the configured limit");
    }
  }
  targets_ = targets;
  command_time_ = now;
  has_command_ = true;
  ++counters_.commands;
  return true;
}

void LowLevelSession::clear_command()
{
  has_command_ = false;
}

std::optional<double> LowLevelSession::state_age(double now) const
{
  if (!state_) {
    return std::nullopt;
  }
  return now - state_->received_at;
}

std::optional<double> LowLevelSession::command_age(double now) const
{
  if (!has_command_) {
    return std::nullopt;
  }
  return now - command_time_;
}

freedog::LowCommand LowLevelSession::build_command() const
{
  freedog::LowCommand command;
  const auto & envelope = config_.envelope;
  for (std::size_t index = 0; index < freedog::JOINT_COUNT; ++index) {
    const auto & target = targets_[index];
    auto & motor = command.motors[index];
    float low = envelope.hip_min;
    float high = envelope.hip_max;
    if (index % 3 == 1) {
      low = envelope.thigh_min;
      high = envelope.thigh_max;
    } else if (index % 3 == 2) {
      low = envelope.calf_min;
      high = envelope.calf_max;
    }
    motor.mode = freedog::MOTOR_MODE_SERVO;
    motor.q = std::clamp(target.q, low, high);
    motor.dq = target.dq;
    motor.tau = target.tau;
    motor.kp = target.kp;
    motor.kd = target.kd;
  }
  for (std::size_t index = freedog::JOINT_COUNT; index < freedog::MOTOR_COUNT; ++index) {
    command.motors[index].mode = freedog::MOTOR_MODE_SERVO;
    command.motors[index].q = freedog::POS_STOP_F;
    command.motors[index].dq = freedog::VEL_STOP_F;
  }
  return command;
}

SessionOutput LowLevelSession::step(double now)
{
  SessionOutput output;
  if (tripped_) {
    output.reason = "Unitree power protection latched; restart the driver to open a new session";
    return output;
  }

  const bool state_fresh = state_ && now >= state_->received_at &&
    now - state_->received_at <= config_.state_timeout;
  const bool command_fresh = has_command_ && now >= command_time_ &&
    now - command_time_ <= config_.command_timeout;
  const bool new_tick = state_ && (!last_used_tick_ || is_newer_tick(state_->tick, *last_used_tick_));

  if (command_fresh && state_fresh && new_tick) {
    auto command = build_command();
    for (std::size_t index = 0; index < freedog::JOINT_COUNT; ++index) {
      if (command.motors[index].q != targets_[index].q) {
        ++counters_.clamped_targets;
      }
    }
    const int result = backend_->apply(command, *state_, config_.power_factor);
    last_used_tick_ = state_->tick;
    auto packet = freedog::encode_low_command(command);
    if (result < 0) {
      tripped_ = true;
      last_active_.reset();
      output.decision = Decision::Trip;
      output.packet = packet;
      output.reason = "Unitree PowerProtect tripped";
      return output;
    }
    if (!packet) {
      ++counters_.rejected_commands;
      has_command_ = false;
      output.reason = "command is outside the UDP wire representation";
      return output;
    }
    last_active_ = packet;
    repeats_ = 0;
    ++counters_.active;
    output.decision = Decision::Active;
    output.packet = packet;
    output.reason = "checked command";
    return output;
  }

  if (command_fresh && state_fresh && last_active_ && repeats_ < config_.max_repeats) {
    ++repeats_;
    ++counters_.repeats;
    output.decision = Decision::Repeat;
    output.packet = last_active_;
    output.reason = "waiting for a new LowState tick";
    return output;
  }

  if (!command_fresh) {
    last_active_.reset();
  }
  if (config_.idle_frames && !command_fresh) {
    ++counters_.idle;
    output.decision = Decision::Idle;
    output.packet = freedog::encode_low_command(freedog::startup_low_command());
    output.reason = "no command: mode 0 frame keeps telemetry";
    return output;
  }

  if (!command_fresh) {
    output.reason = has_command_ ? "command is stale" : "no command";
  } else if (!state_) {
    output.reason = "no LowState yet";
  } else if (!state_fresh) {
    output.reason = "LowState is stale";
  } else {
    output.reason = "no new LowState tick";
  }
  return output;
}

}  // namespace go1_hardware
