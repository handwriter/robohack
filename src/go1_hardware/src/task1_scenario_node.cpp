// Сценарий очного задания № 1: публикует geometry_msgs/Twist в cmd_vel_topic (по умолчанию /cmd_vel)
// с частотой rate_hz по расчёту из task1_scenario.cpp. Походку выполняет go1_t3_preview.
//
//   ~/phase  (std_msgs/String) — текущий элемент: stand, straight, stop, turn, arc, hold, stopped
//   ~/stop   (std_srvs/Trigger) — явная остановка: сразу нулевая команда (стойка) до остановки узла
//
// Нулевая команда — стойка T3, моторы под управлением. Остановка узла прекращает поток команд:
// через 250 мс T3 перестаёт считать, через 50 мс драйвер прекращает активные пакеты.

#include "task1_scenario.hpp"

#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace go1_hardware
{
namespace
{

using geometry_msgs::msg::Twist;
using std_msgs::msg::String;
using std_srvs::srv::Trigger;
using SteadyClock = std::chrono::steady_clock;

class Task1ScenarioNode : public rclcpp::Node
{
public:
  Task1ScenarioNode()
  : Node("go1_task1_scenario")
  {
    rcl_interfaces::msg::ParameterDescriptor startup;
    startup.read_only = true;
    Task1Params params;
    params.start_hold = declare_parameter<double>("start_hold", params.start_hold, startup);
    params.pause = declare_parameter<double>("pause", params.pause, startup);
    params.straight_distance =
      declare_parameter<double>("straight_distance", params.straight_distance, startup);
    params.straight_speed = declare_parameter<double>("straight_speed", params.straight_speed, startup);
    params.turn_angle = declare_parameter<double>("turn_angle", params.turn_angle, startup);
    params.turn_rate = declare_parameter<double>("turn_rate", params.turn_rate, startup);
    params.arc_radius = declare_parameter<double>("arc_radius", params.arc_radius, startup);
    params.arc_speed = declare_parameter<double>("arc_speed", params.arc_speed, startup);
    params.arc_forward = declare_parameter<double>("arc_forward", params.arc_forward, startup);
    params.arc_direction = static_cast<int>(
      declare_parameter<std::int64_t>("arc_direction", params.arc_direction, startup));
    const auto phases = declare_parameter<std::vector<std::string>>(
      "phases", std::vector<std::string>{"straight", "turn", "arc"}, startup);
    const double final_hold = declare_parameter<double>("final_hold", 0.0, startup);
    const auto rate_hz = declare_parameter<std::int64_t>("rate_hz", 50, startup);
    const auto topic = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel", startup);
    if (rate_hz < 10 || rate_hz > 200) {
      throw std::invalid_argument("rate_hz must be 10..200");
    }

    std::string error;
    plan_ = build_task1(params, phases, final_hold, &error);
    if (plan_.empty()) {
      throw std::invalid_argument("scenario rejected: " + error);
    }
    double total = 0.0;
    for (const auto & segment : plan_) {
      if (segment.duration >= 0.0) {
        RCLCPP_INFO(
          get_logger(), "%-8s %6.2f s  vx %+.3f m/s  wz %+.3f rad/s",
          segment.name.c_str(), segment.duration, segment.vx, segment.wz);
        total += segment.duration;
      } else {
        RCLCPP_INFO(get_logger(), "%-8s until stop  vx 0  wz 0", segment.name.c_str());
      }
    }
    RCLCPP_INFO(get_logger(), "scenario %.1f s before final hold, publishing %s", total, topic.c_str());

    cmd_pub_ = create_publisher<Twist>(topic, rclcpp::QoS(10));
    phase_pub_ = create_publisher<String>("~/phase", rclcpp::QoS(1).reliable().transient_local());
    stop_service_ = create_service<Trigger>(
      "~/stop", [this](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> response) {
        stopped_ = true;
        response->success = true;
        response->message = "zero command until the node stops";
      });
    started_ = SteadyClock::now();
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / static_cast<double>(rate_hz)), [this] {on_timer();});
  }

private:
  void on_timer()
  {
    const double elapsed = std::chrono::duration<double>(SteadyClock::now() - started_).count();
    Twist command;
    std::string phase;
    if (stopped_) {
      phase = "stopped";
    } else {
      const auto sample = sample_task1(plan_, elapsed);
      if (sample.finished) {
        set_phase("done");
        RCLCPP_INFO(get_logger(), "scenario finished, command stream stops");
        timer_->cancel();
        rclcpp::shutdown();
        return;
      }
      phase = plan_[sample.index].name;
      command.linear.x = sample.vx;
      command.angular.z = sample.wz;
    }
    cmd_pub_->publish(command);
    set_phase(phase);
  }

  void set_phase(const std::string & phase)
  {
    if (phase == phase_) {
      return;
    }
    phase_ = phase;
    const double elapsed = std::chrono::duration<double>(SteadyClock::now() - started_).count();
    RCLCPP_INFO(get_logger(), "t=%6.2f s  %s", elapsed, phase.c_str());
    String message;
    message.data = phase;
    phase_pub_->publish(message);
  }

  std::vector<Segment> plan_;
  SteadyClock::time_point started_;
  bool stopped_ = false;
  std::string phase_;
  rclcpp::Publisher<Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<String>::SharedPtr phase_pub_;
  rclcpp::Service<Trigger>::SharedPtr stop_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace
}  // namespace go1_hardware

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int status = 0;
  try {
    rclcpp::spin(std::make_shared<go1_hardware::Task1ScenarioNode>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("go1_task1_scenario"), "%s", error.what());
    status = 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return status;
}
