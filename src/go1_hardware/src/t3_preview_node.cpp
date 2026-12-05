#include "low_state_wire.hpp"
#include "t3_checkpoint.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/string.hpp"
#include "unitree_go/msg/low_cmd.hpp"

namespace go1_hardware
{
namespace
{

using go1_locomotion::Observation;
using go1_locomotion::Vector3;
using geometry_msgs::msg::Twist;
using geometry_msgs::msg::TwistStamped;
using sensor_msgs::msg::JointState;
using std_msgs::msg::String;
using unitree_go::msg::LowCmd;
using unitree_go::msg::LowState;
using SteadyClock = std::chrono::steady_clock;
using TimePoint = SteadyClock::time_point;
using Milliseconds = std::chrono::milliseconds;
using Nanoseconds = std::chrono::nanoseconds;

constexpr std::int64_t NANOSECONDS_PER_SECOND = 1000000000;
constexpr std::array JOINT_NAMES{
  "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
  "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
  "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
  "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint"
};

template<typename Value>
struct FreshInput
{
  Value value;
  TimePoint expires;
};

std::optional<Observation> read_observation(const LowState & message)
{
  Observation state{};
  for (std::size_t joint = 0; joint < state.q.size(); ++joint) {
    const auto & motor = message.motor_state[joint];
    if (!std::isfinite(motor.q) || std::abs(motor.q) > 6.3 || !std::isfinite(motor.dq)) {
      return std::nullopt;
    }
    state.q[joint] = motor.q;
    state.dq[joint] = motor.dq;
  }
  const auto & imu = message.imu_state;
  std::copy(imu.quaternion.begin(), imu.quaternion.end(), state.quaternion.begin());
  std::copy(imu.gyroscope.begin(), imu.gyroscope.end(), state.gyro.begin());
  const double norm_squared = std::inner_product(
    state.quaternion.begin(), state.quaternion.end(), state.quaternion.begin(), 0.);
  if (!std::isfinite(norm_squared) || norm_squared < 0.25 || norm_squared > 2.25 ||
    !std::all_of(state.gyro.begin(), state.gyro.end(), [](double v) {return std::isfinite(v);}))
  {
    return std::nullopt;
  }
  return state;
}

class T3PreviewNode : public rclcpp::Node
{
public:
  T3PreviewNode()
  : Node("go1_t3_preview"),
    state_timeout_(timeout_parameter("state_timeout_ms", 100)),
    command_timeout_(timeout_parameter("command_timeout_ms", 250))
  {
    const auto qos = rclcpp::QoS(1).best_effort();
    output_.name.assign(JOINT_NAMES.begin(), JOINT_NAMES.end());
    output_.position.resize(JOINT_NAMES.size());
    output_.velocity.resize(JOINT_NAMES.size());
    output_.effort.resize(JOINT_NAMES.size());
    targets_ = create_publisher<JointState>("~/targets", qos);
    status_ = create_publisher<String>("~/status", rclcpp::QoS(1).reliable().transient_local());
    state_sub_ = create_subscription<LowState>(
      "/lowstate", qos, [this](const LowState & state) {on_state(state);});
    command_sub_ = create_subscription<TwistStamped>(
      "~/cmd_vel", qos, [this](const TwistStamped & command) {on_command(command);});
    rcl_interfaces::msg::ParameterDescriptor startup_only;
    startup_only.read_only = true;
    // Общий топик оператора и сценария (geometry_msgs/Twist). Свежесть считается от приёма:
    // команда действует command_timeout_ms. Пустая строка отключает подписку.
    const auto cmd_vel_topic = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel", startup_only);
    if (!cmd_vel_topic.empty()) {
      twist_sub_ = create_subscription<Twist>(
        cmd_vel_topic, qos, [this](const Twist & command) {on_twist(command);});
    }
    // true: цели T3 уходят в lowcmd_topic (по договорённости /lowcmd_bare) для go1_lowlevel_driver.
    // Kp и момент нарастают от нуля за engage_time секунд после каждого (пере)запуска расчёта,
    // Kd действует сразу.
    publish_lowcmd_ = declare_parameter<bool>("publish_lowcmd", false, startup_only);
    const auto lowcmd_topic = declare_parameter<std::string>("lowcmd_topic", "/lowcmd_bare", startup_only);
    engage_time_ = declare_parameter<double>("engage_time", 3.0, startup_only);
    if (!(engage_time_ >= 0.0) || engage_time_ > 30.0) {
      throw std::invalid_argument("engage_time must be between 0 and 30 s");
    }
    if (publish_lowcmd_) {
      lowcmd_ = create_publisher<LowCmd>(lowcmd_topic, qos);
    }
    timer_ = create_wall_timer(
      std::chrono::duration<double>(go1_locomotion::CONTROL_PERIOD),
      [this] {on_timer();});
  }

private:
  Milliseconds timeout_parameter(const std::string & name, std::int64_t default_value)
  {
    rcl_interfaces::msg::ParameterDescriptor startup_only;
    startup_only.read_only = true;
    const auto ms = declare_parameter<std::int64_t>(name, default_value, startup_only);
    if (ms < 1 || ms > 10000) {
      throw std::invalid_argument(name + " must be between 1 and 10000");
    }
    return Milliseconds(ms);
  }

  void expire_inputs(TimePoint now)
  {
    if (state_ && now >= state_->expires) {
      state_.reset();
      command_.reset();
    }
    if (command_ && now >= command_->expires) {
      command_.reset();
    }
    if (!command_ && last_step_) {
      policy_.reset();
      last_step_.reset();
      engaged_since_.reset();
    }
  }

  void on_state(const LowState & message)
  {
    const auto now = SteadyClock::now();
    expire_inputs(now);
    if (last_tick_ && !is_newer_tick(message.tick, *last_tick_)) {
      return;
    }
    if (const auto observation = read_observation(message)) {
      if (!state_) {
        // A command already queued before recovery cannot resume computation.
        commands_after_ = wall_clock_.now().nanoseconds();
      }
      state_ = FreshInput<Observation>{*observation, now + state_timeout_};
      last_tick_ = message.tick;
    }
  }

  void on_command(const TwistStamped & message)
  {
    const auto now = SteadyClock::now();
    const auto wall_now = wall_clock_.now().nanoseconds();
    expire_inputs(now);
    const auto & stamp = message.header.stamp;
    if (!state_ || stamp.sec < 0 || stamp.nanosec >= NANOSECONDS_PER_SECOND) {
      return;
    }
    const auto sent = stamp.sec * NANOSECONDS_PER_SECOND + stamp.nanosec;
    if (sent <= commands_after_ || sent <= last_command_stamp_ || sent > wall_now) {
      return;
    }
    const auto remaining = command_timeout_ - Nanoseconds(wall_now - sent);
    if (remaining <= Nanoseconds::zero()) {
      return;
    }
    last_command_stamp_ = sent;
    const auto & twist = message.twist;
    const Vector3 velocity{twist.linear.x, twist.linear.y, twist.angular.z};
    if (!std::all_of(velocity.begin(), velocity.end(), [](double v) {return std::isfinite(v);})) {
      command_.reset();
      expire_inputs(now);
      return;
    }
    command_ = FreshInput<Vector3>{velocity, now + remaining};
  }

  void on_twist(const Twist & twist)
  {
    const auto now = SteadyClock::now();
    expire_inputs(now);
    if (!state_) {
      return;
    }
    const Vector3 velocity{twist.linear.x, twist.linear.y, twist.angular.z};
    if (!std::all_of(velocity.begin(), velocity.end(), [](double v) {return std::isfinite(v);})) {
      command_.reset();
      expire_inputs(now);
      return;
    }
    command_ = FreshInput<Vector3>{velocity, now + command_timeout_};
  }

  void report(const char * value)
  {
    if (reported_status_ != value) {
      reported_status_ = value;
      String message;
      message.data = value;
      status_->publish(message);
    }
  }

  void on_timer()
  {
    const auto now = SteadyClock::now();
    expire_inputs(now);
    if (!state_) {
      report("waiting_for_lowstate");
      return;
    }
    if (!command_) {
      report("waiting_for_cmd_vel");
      return;
    }
    double dt = go1_locomotion::CONTROL_PERIOD;
    if (last_step_) {
      const auto elapsed = std::chrono::duration<double>(now - *last_step_).count();
      if (elapsed <= go1_locomotion::MAX_DT) {
        dt = elapsed;
      } else {
        policy_.reset();
        engaged_since_.reset();
      }
    }
    last_step_ = now;
    const auto computed = policy_.step(dt, state_->value, command_->value);
    output_.header.stamp = wall_clock_.now();
    std::copy(computed.q.begin(), computed.q.end(), output_.position.begin());
    std::copy(computed.dq.begin(), computed.dq.end(), output_.velocity.begin());
    std::copy(computed.tau.begin(), computed.tau.end(), output_.effort.begin());
    targets_->publish(output_);
    if (lowcmd_) {
      publish_lowcmd(now, computed);
      report("lowcmd");
    } else {
      report("preview");
    }
  }

  void publish_lowcmd(TimePoint now, const go1_locomotion::MotorTargets & computed)
  {
    if (!engaged_since_) {
      engaged_since_ = now;
    }
    const double elapsed = std::chrono::duration<double>(now - *engaged_since_).count();
    const double alpha = engage_time_ > 0.0 ? std::clamp(elapsed / engage_time_, 0.0, 1.0) : 1.0;
    LowCmd message;
    message.head = {0xfe, 0xef};
    message.level_flag = 0xff;
    for (std::size_t joint = 0; joint < computed.q.size(); ++joint) {
      auto & motor = message.motor_cmd[joint];
      motor.mode = 0x0a;
      motor.q = static_cast<float>(computed.q[joint]);
      motor.dq = static_cast<float>(computed.dq[joint]);
      motor.tau = static_cast<float>(alpha * computed.tau[joint]);
      motor.kp = static_cast<float>(alpha * computed.kp);
      motor.kd = static_cast<float>(computed.kd);
    }
    lowcmd_->publish(message);
  }

  rclcpp::Clock wall_clock_{RCL_SYSTEM_TIME};
  const Milliseconds state_timeout_;
  const Milliseconds command_timeout_;
  go1_locomotion::WalkingPolicy policy_{T3_CHECKPOINT};
  std::optional<FreshInput<Observation>> state_;
  std::optional<FreshInput<Vector3>> command_;
  std::optional<std::uint32_t> last_tick_;
  std::optional<TimePoint> last_step_;
  std::int64_t commands_after_ = 0;
  std::int64_t last_command_stamp_ = 0;
  std::string reported_status_;
  JointState output_;
  rclcpp::Publisher<JointState>::SharedPtr targets_;
  rclcpp::Publisher<String>::SharedPtr status_;
  rclcpp::Subscription<LowState>::SharedPtr state_sub_;
  rclcpp::Subscription<TwistStamped>::SharedPtr command_sub_;
  rclcpp::Subscription<Twist>::SharedPtr twist_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  bool publish_lowcmd_ = false;
  double engage_time_ = 3.0;
  std::optional<TimePoint> engaged_since_;
  rclcpp::Publisher<LowCmd>::SharedPtr lowcmd_;
};

}  // namespace
}  // namespace go1_hardware

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int status = 0;
  try {
    rclcpp::spin(std::make_shared<go1_hardware::T3PreviewNode>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("go1_t3_preview"), "%s", error.what());
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
