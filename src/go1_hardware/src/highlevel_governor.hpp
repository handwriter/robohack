#pragma once

// Решает, какой HighCmd отправлять штатной походке Unitree, по командам скорости и времени.
// Без ROS и сокетов, чтобы логику можно было проверить тестами на любой машине.

#include <string>

#include "freedog_wire.hpp"

namespace go1_hardware
{

struct GovernorLimits
{
  double max_forward = 0.6;      // м/с вперёд
  double max_backward = 0.3;     // м/с назад
  double max_lateral = 0.2;      // м/с вбок
  double max_yaw_rate = 0.6;     // рад/с
  double linear_accel = 1.0;     // м/с² на разгон и торможение
  double yaw_accel = 2.0;        // рад/с²
  double deadband = 0.02;        // меньшие команды считаются нулём
  double command_timeout = 0.3;  // с, после этого команда считается нулевой
  double settle_time = 1.0;      // с ходьбы на месте после остановки перед стойкой
  double stand_up_time = 2.0;    // с режима StandUp перед переходом в стойку
};

struct VelocityCommand
{
  double forward = 0.0;
  double lateral = 0.0;
  double yaw_rate = 0.0;
};

enum class GovernorPhase
{
  Neutral,     // ещё не двигались: mode 0, штатная стойка
  Walking,     // mode 2, скорость следует за командой
  Settling,    // mode 2 с нулевой скоростью, походка затухает
  Standing,    // mode 1, стойка
  LyingDown,   // mode 5, робот ложится и лежит
  StandingUp,  // mode 6, робот встаёт
};

const char * phase_name(GovernorPhase phase);

class HighLevelGovernor
{
public:
  explicit HighLevelGovernor(GovernorLimits limits);

  void set_command(const VelocityCommand & command, double now);
  // Фиксирует остановку: команды игнорируются до resume().
  void stop();
  void resume();
  bool stopped() const {return stopped_;}
  // Лечь можно только из стойки, встать — только лёжа. false, если переход сейчас недопустим.
  bool stand_down(double now);
  bool stand_up(double now);

  freedog::HighCommand step(double now);

  GovernorPhase phase() const {return phase_;}
  const VelocityCommand & velocity() const {return velocity_;}

private:
  VelocityCommand limited(const VelocityCommand & command) const;

  GovernorLimits limits_;
  GovernorPhase phase_ = GovernorPhase::Neutral;
  double phase_since_ = 0.0;
  VelocityCommand command_{};
  double command_time_ = 0.0;
  bool has_command_ = false;
  bool stopped_ = false;
  bool has_step_ = false;
  double last_step_ = 0.0;
  VelocityCommand velocity_{};
};

}  // namespace go1_hardware
