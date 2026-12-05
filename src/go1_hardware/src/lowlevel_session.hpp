#pragma once

// Сеанс низкоуровневого управления Go1 по правилам форка FreeDog (Go1Safety.build / send_safe):
// свежая телеметрия, новый tick на каждый активный пакет, свежая команда, штатные
// PositionLimit и PowerProtect Unitree, блокировка после срабатывания защиты.
// Без ROS и сокетов: защита Unitree подключается через SafetyBackend.

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "freedog_wire.hpp"

namespace go1_hardware
{

struct JointTarget
{
  float q = 0.0f;
  float dq = 0.0f;
  float tau = 0.0f;
  float kp = 0.0f;
  float kd = 0.0f;
};

using JointTargets = std::array<JointTarget, freedog::JOINT_COUNT>;

struct JointFeedback
{
  float q = 0.0f;
  float dq = 0.0f;
  float tau_est = 0.0f;
};

struct StateSnapshot
{
  std::uint32_t tick = 0;
  std::array<JointFeedback, freedog::JOINT_COUNT> joints{};
  double received_at = 0.0;  // монотонные секунды
};

// Штатная защита Unitree. apply() применяет PositionLimit и PowerProtect к команде на месте
// и возвращает результат PowerProtect: 1 в норме, отрицательное значение при срабатывании.
class SafetyBackend
{
public:
  virtual ~SafetyBackend() = default;
  virtual int apply(freedog::LowCommand & command, const StateSnapshot & state, int power_factor) = 0;
};

struct JointEnvelope
{
  // Дополнительная к PositionLimit оболочка по типам суставов, рад. Запас от сближения
  // бедра с голенью и перекрещивания лап; цели за её пределами прижимаются к границе.
  float hip_min = -0.6f;
  float hip_max = 0.6f;
  float thigh_min = -0.6f;
  float thigh_max = 2.6f;
  float calf_min = -2.6f;
  float calf_max = -0.9f;
};

struct SessionConfig
{
  double state_timeout = 0.02;    // с, как state_timeout в CONFIG.json FreeDog
  double command_timeout = 0.05;  // с, как command_timeout
  int power_factor = 9;           // 1..10, как в Walk These Ways и примерах FreeDog
  float max_kp = 100.0f;  // T3 использует Kp 87,4
  float max_kd = 4.0f;
  float max_tau = 15.0f;
  int max_repeats = 3;            // повтор последнего проверенного пакета, пока нет нового tick
  bool idle_frames = false;       // без команды слать стартовый кадр mode=0 (моторы без момента)
  JointEnvelope envelope;
};

enum class Decision
{
  None,    // ничего не отправлять
  Active,  // новый проверенный пакет
  Repeat,  // повтор последнего проверенного пакета
  Idle,    // стартовый кадр mode=0 с нулевыми параметрами
  Trip,    // сработала защита: один пакет с mode=0, дальше блокировка
};

const char * decision_name(Decision decision);

struct SessionOutput
{
  Decision decision = Decision::None;
  std::optional<freedog::LowCmdPacket> packet;
  const char * reason = "";
};

struct SessionCounters
{
  std::uint64_t states = 0;
  std::uint64_t old_ticks = 0;
  std::uint64_t commands = 0;
  std::uint64_t rejected_commands = 0;
  std::uint64_t active = 0;
  std::uint64_t repeats = 0;
  std::uint64_t idle = 0;
  std::uint64_t clamped_targets = 0;
};

class LowLevelSession
{
public:
  LowLevelSession(SessionConfig config, std::unique_ptr<SafetyBackend> backend);

  // Принимает разобранный кадр. Повторный и старый tick отбрасываются.
  void on_state(const StateSnapshot & state);
  // Принимает 12 целей в порядке FR, FL, RR, RL (hip, thigh, calf). false и причина, если отклонено.
  bool on_command(const JointTargets & targets, double now, std::string * reason = nullptr);
  void clear_command();

  SessionOutput step(double now);

  bool tripped() const {return tripped_;}
  const SessionCounters & counters() const {return counters_;}
  std::optional<double> state_age(double now) const;
  std::optional<double> command_age(double now) const;

private:
  freedog::LowCommand build_command() const;

  SessionConfig config_;
  std::unique_ptr<SafetyBackend> backend_;
  std::optional<StateSnapshot> state_;
  std::optional<std::uint32_t> last_used_tick_;
  JointTargets targets_{};
  double command_time_ = 0.0;
  bool has_command_ = false;
  std::optional<freedog::LowCmdPacket> last_active_;
  int repeats_ = 0;
  bool tripped_ = false;
  SessionCounters counters_;
};

}  // namespace go1_hardware
