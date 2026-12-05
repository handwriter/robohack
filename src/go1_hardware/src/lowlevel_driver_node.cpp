// ROS 2-драйвер низкоуровневого управления Go1 Pro на основе форка FreeDog и защиты Unitree.
// LowState UDP (192.168.123.10:8007 -> local_ip:8090) -> /lowstate (unitree_go/msg/LowState).
// command_topic (по умолчанию /lowcmd_bare, unitree_go/msg/LowCmd, первые 12 моторов, mode=10) -> проверки сеанса ->
// Safety::PositionLimit -> Safety::PowerProtect -> LowCmd UDP 614 байт.
//
// Без enable_motion:=true узел только слушает порт и ничего не отправляет.
// С enable_motion:=true допускается только на кране, с инструктором и аварийной остановкой.

#include "freedog_wire.hpp"
#include "low_state_wire.hpp"
#include "lowlevel_session.hpp"
#include "udp_link.hpp"
#include "unitree_safety_backend.hpp"

#include <chrono>
#include <cstdio>
#include <memory>
#include <string>
#include <system_error>

#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "unitree_go/msg/low_cmd.hpp"
#include "unitree_go/msg/low_state.hpp"

namespace go1_hardware
{
namespace
{

using std_srvs::srv::Trigger;
using unitree_go::msg::LowCmd;
using unitree_go::msg::LowState;
using SteadyClock = std::chrono::steady_clock;

double seconds_since_start()
{
  static const auto start = SteadyClock::now();
  return std::chrono::duration<double>(SteadyClock::now() - start).count();
}

class LowLevelDriver : public rclcpp::Node
{
public:
  LowLevelDriver()
  : Node("go1_lowlevel_driver")
  {
    rcl_interfaces::msg::ParameterDescriptor startup;
    startup.read_only = true;
    enable_motion_ = declare_parameter<bool>("enable_motion", false, startup);
    allow_startup_packet_ = declare_parameter<bool>("allow_startup_packet", false, startup);
    const auto local_ip = declare_parameter<std::string>("local_ip", "192.168.123.16", startup);
    const auto local_port = declare_parameter<std::int64_t>("local_port", 8090, startup);
    const auto peer_ip = declare_parameter<std::string>("peer_ip", "192.168.123.10", startup);
    const auto peer_port = declare_parameter<std::int64_t>("peer_port", 8007, startup);
    const auto rate_hz = declare_parameter<std::int64_t>("rate_hz", 500, startup);
    if (rate_hz < 50 || rate_hz > 1000) {
      throw std::invalid_argument("rate_hz must be between 50 and 1000");
    }

    SessionConfig config;
    config.state_timeout = declare_parameter<double>("state_timeout", config.state_timeout, startup);
    config.command_timeout =
      declare_parameter<double>("command_timeout", config.command_timeout, startup);
    config.power_factor = static_cast<int>(
      declare_parameter<std::int64_t>("power_factor", config.power_factor, startup));
    config.max_kp = static_cast<float>(declare_parameter<double>("max_kp", config.max_kp, startup));
    config.max_kd = static_cast<float>(declare_parameter<double>("max_kd", config.max_kd, startup));
    config.max_tau = static_cast<float>(declare_parameter<double>("max_tau", config.max_tau, startup));
    config.max_repeats = static_cast<int>(
      declare_parameter<std::int64_t>("max_repeats", config.max_repeats, startup));
    config.idle_frames = declare_parameter<bool>("idle_frames", config.idle_frames, startup);
    auto & envelope = config.envelope;
    envelope.hip_min = static_cast<float>(declare_parameter<double>("hip_min", envelope.hip_min, startup));
    envelope.hip_max = static_cast<float>(declare_parameter<double>("hip_max", envelope.hip_max, startup));
    envelope.thigh_min =
      static_cast<float>(declare_parameter<double>("thigh_min", envelope.thigh_min, startup));
    envelope.thigh_max =
      static_cast<float>(declare_parameter<double>("thigh_max", envelope.thigh_max, startup));
    envelope.calf_min =
      static_cast<float>(declare_parameter<double>("calf_min", envelope.calf_min, startup));
    envelope.calf_max =
      static_cast<float>(declare_parameter<double>("calf_max", envelope.calf_max, startup));
    idle_frames_ = config.idle_frames;
    session_ = std::make_unique<LowLevelSession>(config, std::make_unique<UnitreeSafetyBackend>());

    link_ = std::make_unique<UdpLink>(
      make_endpoint(local_ip, local_port), make_endpoint(peer_ip, peer_port));

    state_pub_ = create_publisher<LowState>("/lowstate", rclcpp::QoS(1).best_effort());
    status_pub_ = create_publisher<std_msgs::msg::String>("~/status", rclcpp::QoS(10));
    // Договорённость команды: походка T3 публикует /lowcmd_bare. С блоком безопасности
    // go1_safety между ними драйвер слушает его выход: command_topic:=/lowcmd.
    const auto command_topic = declare_parameter<std::string>("command_topic", "/lowcmd_bare", startup);
    command_sub_ = create_subscription<LowCmd>(
      command_topic, rclcpp::QoS(1).best_effort(), [this](const LowCmd & message) {on_command(message);});
    startup_service_ = create_service<Trigger>(
      "~/request_telemetry",
      [this](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> response) {
        request_telemetry(*response);
      });

    control_timer_ = create_wall_timer(
      std::chrono::microseconds(1000000 / rate_hz), [this] {control_step();});
    status_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this] {publish_status();});

    if (enable_motion_) {
      RCLCPP_WARN(
        get_logger(), "MOTION ENABLED: %s:%ld -> %s:%ld at %ld Hz, power_factor %d%s",
        local_ip.c_str(), local_port, peer_ip.c_str(), peer_port, rate_hz, config.power_factor,
        idle_frames_ ? ", idle mode-0 frames on" : "");
    } else {
      RCLCPP_INFO(
        get_logger(), "Passive: listening on %s:%ld, nothing will be sent",
        local_ip.c_str(), local_port);
    }
  }

private:
  void on_command(const LowCmd & message)
  {
    JointTargets targets;
    for (std::size_t index = 0; index < targets.size(); ++index) {
      const auto & motor = message.motor_cmd[index];
      if (motor.mode != freedog::MOTOR_MODE_SERVO) {
        session_->clear_command();
        last_rejection_ = "motor mode must be 10 (servo) for all 12 joints";
        return;
      }
      targets[index] = {motor.q, motor.dq, motor.tau, motor.kp, motor.kd};
    }
    std::string reason;
    if (!session_->on_command(targets, seconds_since_start(), &reason)) {
      last_rejection_ = reason;
    }
  }

  void control_step()
  {
    const double now = seconds_since_start();
    try {
      link_->drain([this, now](const std::uint8_t * data, std::size_t size) {
          auto state = decode_low_state(data, size);
          if (!state) {
            ++bad_states_;
            return;
          }
          StateSnapshot snapshot;
          snapshot.tick = state->tick;
          snapshot.received_at = now;
          for (std::size_t index = 0; index < snapshot.joints.size(); ++index) {
            const auto & motor = state->motor_state[index];
            snapshot.joints[index] = {motor.q, motor.dq, motor.tau_est};
          }
          session_->on_state(snapshot);
          state_pub_->publish(*state);
        });
    } catch (const std::system_error & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "receive: %s", error.what());
    }

    const auto output = session_->step(now);
    last_decision_ = output.decision;
    last_reason_ = output.reason;
    if (output.decision == Decision::Trip) {
      RCLCPP_ERROR(get_logger(), "Unitree PowerProtect tripped: mode 0 sent, session latched");
    }
    if (enable_motion_ && output.packet) {
      if (!link_->send(output.packet->data(), output.packet->size())) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "LowCmd send failed");
      }
    }
  }

  void request_telemetry(Trigger::Response & response)
  {
    response.success = false;
    if (!enable_motion_) {
      response.message = "enable_motion is false: start the driver with enable_motion:=true";
    } else if (!allow_startup_packet_) {
      response.message = "allow_startup_packet is false";
    } else if (session_->tripped()) {
      response.message = "session is latched after a power protection trip";
    } else {
      const auto packet = freedog::encode_low_command(freedog::startup_low_command());
      response.success = packet && link_->send(packet->data(), packet->size());
      response.message = response.success ? "startup packet sent (mode 0, zero gains)" : "send failed";
    }
  }

  void publish_status()
  {
    const double now = seconds_since_start();
    const auto & counters = session_->counters();
    const auto state_age = session_->state_age(now);
    const auto command_age = session_->command_age(now);
    char ages[96];
    std::snprintf(ages, sizeof(ages), "state %s, command %s",
      state_age ? (std::to_string(static_cast<int>(*state_age * 1000)) + " ms").c_str() : "none",
      command_age ? (std::to_string(static_cast<int>(*command_age * 1000)) + " ms").c_str() : "none");
    char text[640];
    std::snprintf(
      text, sizeof(text),
      "%s%s | last %s: %s | %s | states %lu old %lu bad %lu | active %lu repeat %lu idle %lu "
      "clamped %lu rejected %lu%s%s | udp sent %lu errors %lu",
      enable_motion_ ? "motion" : "passive", session_->tripped() ? " TRIPPED" : "",
      decision_name(last_decision_), last_reason_, ages,
      static_cast<unsigned long>(counters.states), static_cast<unsigned long>(counters.old_ticks),
      static_cast<unsigned long>(bad_states_), static_cast<unsigned long>(counters.active),
      static_cast<unsigned long>(counters.repeats), static_cast<unsigned long>(counters.idle),
      static_cast<unsigned long>(counters.clamped_targets),
      static_cast<unsigned long>(counters.rejected_commands),
      last_rejection_.empty() ? "" : " (last: ", last_rejection_.empty() ? "" : (last_rejection_ + ")").c_str(),
      static_cast<unsigned long>(link_->sent()), static_cast<unsigned long>(link_->send_errors()));
    std_msgs::msg::String message;
    message.data = text;
    status_pub_->publish(message);
  }

  bool enable_motion_ = false;
  bool allow_startup_packet_ = false;
  bool idle_frames_ = false;
  std::unique_ptr<LowLevelSession> session_;
  std::unique_ptr<UdpLink> link_;
  Decision last_decision_ = Decision::None;
  const char * last_reason_ = "";
  std::string last_rejection_;
  std::uint64_t bad_states_ = 0;

  rclcpp::Publisher<LowState>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<LowCmd>::SharedPtr command_sub_;
  rclcpp::Service<Trigger>::SharedPtr startup_service_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};

}  // namespace
}  // namespace go1_hardware

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int status = 0;
  try {
    rclcpp::spin(std::make_shared<go1_hardware::LowLevelDriver>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("go1_lowlevel_driver"), "%s", error.what());
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
