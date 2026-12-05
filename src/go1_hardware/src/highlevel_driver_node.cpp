// ROS 2-драйвер штатной походки Unitree Go1 на основе форка FreeDog.
// /cmd_vel (geometry_msgs/Twist) -> HighCmd UDP на Raspberry Pi (192.168.123.161:8082).
// HighState из ответов -> /odom, /imu/data, /joint_states, TF odom -> base_link.
//
// Без enable_motion:=true узел не отправляет ни одного пакета: только считает и публикует,
// что отправил бы. Одновременно с низкоуровневым драйвером не запускать.

#include "freedog_wire.hpp"
#include "highlevel_governor.hpp"
#include "udp_link.hpp"

#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <system_error>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace go1_hardware
{
namespace
{

using freedog::DecodeError;
using freedog::HighStateFrame;
using geometry_msgs::msg::Twist;
using std_srvs::srv::Trigger;
using SteadyClock = std::chrono::steady_clock;

constexpr std::array<const char *, 12> JOINT_NAMES{
  "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
  "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
  "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
  "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint"};

double seconds_since_start()
{
  static const auto start = SteadyClock::now();
  return std::chrono::duration<double>(SteadyClock::now() - start).count();
}

class HighLevelDriver : public rclcpp::Node
{
public:
  HighLevelDriver()
  : Node("go1_highlevel_driver"),
    governor_(read_limits())
  {
    rcl_interfaces::msg::ParameterDescriptor startup;
    startup.read_only = true;
    enable_motion_ = declare_parameter<bool>("enable_motion", false, startup);
    const auto local_ip = declare_parameter<std::string>("local_ip", "192.168.123.16", startup);
    const auto local_port = declare_parameter<std::int64_t>("local_port", 8091, startup);
    const auto peer_ip = declare_parameter<std::string>("peer_ip", "192.168.123.161", startup);
    const auto peer_port = declare_parameter<std::int64_t>("peer_port", 8082, startup);
    const auto rate_hz = declare_parameter<std::int64_t>("rate_hz", 500, startup);
    state_timeout_ = declare_parameter<double>("state_timeout", 0.1, startup);
    verify_crc_ = declare_parameter<bool>("verify_state_crc", true, startup);
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom", startup);
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link", startup);
    publish_tf_ = declare_parameter<bool>("publish_tf", true, startup);
    if (rate_hz < 50 || rate_hz > 1000) {
      throw std::invalid_argument("rate_hz must be between 50 and 1000");
    }

    if (enable_motion_) {
      link_ = std::make_unique<UdpLink>(
        make_endpoint(local_ip, local_port), make_endpoint(peer_ip, peer_port));
    }

    command_sub_ = create_subscription<Twist>(
      "/cmd_vel", rclcpp::QoS(10), [this](const Twist & message) {
        governor_.set_command(
          {message.linear.x, message.linear.y, message.angular.z}, seconds_since_start());
      });
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom", rclcpp::QoS(10));
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/imu/data", rclcpp::SensorDataQoS());
    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", rclcpp::QoS(10));
    status_pub_ = create_publisher<std_msgs::msg::String>("~/status", rclcpp::QoS(10));
    if (publish_tf_) {
      tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

    add_service("~/stop", [this](std::string & reason) {
        governor_.stop();
        reason = "stop latched, /cmd_vel ignored until ~/resume";
        return true;
      });
    add_service("~/resume", [this](std::string & reason) {
        governor_.resume();
        reason = "resumed, waiting for a new /cmd_vel";
        return true;
      });
    add_service("~/stand_down", [this](std::string & reason) {
        const bool ok = governor_.stand_down(seconds_since_start());
        reason = ok ? "lying down" : "stand still first (phase " +
        std::string(phase_name(governor_.phase())) + ")";
        return ok;
      });
    add_service("~/stand_up", [this](std::string & reason) {
        const bool ok = governor_.stand_up(seconds_since_start());
        reason = ok ? "standing up" : "robot is not lying";
        return ok;
      });

    control_timer_ = create_wall_timer(
      std::chrono::microseconds(1000000 / rate_hz), [this] {control_step();});
    status_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this] {publish_status();});

    RCLCPP_INFO(
      get_logger(), "%s: %s:%ld -> %s:%ld at %ld Hz",
      enable_motion_ ? "MOTION ENABLED" : "dry run, no packets will be sent",
      local_ip.c_str(), local_port, peer_ip.c_str(), peer_port, rate_hz);
  }

private:
  GovernorLimits read_limits()
  {
    rcl_interfaces::msg::ParameterDescriptor startup;
    startup.read_only = true;
    GovernorLimits limits;
    limits.max_forward = declare_parameter<double>("max_forward", limits.max_forward, startup);
    limits.max_backward = declare_parameter<double>("max_backward", limits.max_backward, startup);
    limits.max_lateral = declare_parameter<double>("max_lateral", limits.max_lateral, startup);
    limits.max_yaw_rate = declare_parameter<double>("max_yaw_rate", limits.max_yaw_rate, startup);
    limits.linear_accel = declare_parameter<double>("linear_accel", limits.linear_accel, startup);
    limits.yaw_accel = declare_parameter<double>("yaw_accel", limits.yaw_accel, startup);
    limits.deadband = declare_parameter<double>("deadband", limits.deadband, startup);
    limits.command_timeout =
      declare_parameter<double>("command_timeout", limits.command_timeout, startup);
    limits.settle_time = declare_parameter<double>("settle_time", limits.settle_time, startup);
    limits.stand_up_time = declare_parameter<double>("stand_up_time", limits.stand_up_time, startup);
    return limits;
  }

  template<typename Handler>
  void add_service(const std::string & name, Handler handler)
  {
    // Явный std::function: gcc 7.5 на Jetson не выводит сигнатуру лямбды внутри шаблона.
    std::function<void(std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response>)> callback =
      [handler](std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> response) mutable {
        response->success = handler(response->message);
      };
    services_.push_back(create_service<Trigger>(name, callback));
  }

  void control_step()
  {
    const double now = seconds_since_start();
    if (link_) {
      try {
        link_->drain([this, now](const std::uint8_t * data, std::size_t size) {
            DecodeError error;
            if (auto state = freedog::decode_high_state(data, size, verify_crc_, &error)) {
              state_ = *state;
              state_time_ = now;
              ++states_;
              publish_state(*state);
            } else {
              ++bad_states_;
              last_error_ = error;
            }
          });
      } catch (const std::system_error & error) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "receive: %s", error.what());
      }
    }

    last_command_ = governor_.step(now);
    if (link_) {
      const auto packet = freedog::encode_high_command(last_command_);
      if (!link_->send(packet.data(), packet.size())) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "HighCmd send failed");
      }
    }
  }

  void publish_state(const HighStateFrame & state)
  {
    const auto stamp = now();
    const double yaw = state.rpy[2];

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = state.position[0];
    odom.pose.pose.position.y = state.position[1];
    odom.pose.pose.orientation.z = std::sin(yaw / 2.0);
    odom.pose.pose.orientation.w = std::cos(yaw / 2.0);
    odom.twist.twist.linear.x = state.velocity[0];
    odom.twist.twist.linear.y = state.velocity[1];
    odom.twist.twist.angular.z = state.yaw_speed;
    for (const int index : {0, 7, 14, 21, 28, 35}) {
      odom.pose.covariance[index] = 0.05;
      odom.twist.covariance[index] = 0.02;
    }
    odom_pub_->publish(odom);

    if (tf_) {
      geometry_msgs::msg::TransformStamped transform;
      transform.header = odom.header;
      transform.child_frame_id = base_frame_;
      transform.transform.translation.x = odom.pose.pose.position.x;
      transform.transform.translation.y = odom.pose.pose.position.y;
      transform.transform.rotation = odom.pose.pose.orientation;
      tf_->sendTransform(transform);
    }

    sensor_msgs::msg::Imu imu;
    imu.header.stamp = stamp;
    imu.header.frame_id = base_frame_;
    imu.orientation.w = state.quaternion[0];
    imu.orientation.x = state.quaternion[1];
    imu.orientation.y = state.quaternion[2];
    imu.orientation.z = state.quaternion[3];
    imu.angular_velocity.x = state.gyroscope[0];
    imu.angular_velocity.y = state.gyroscope[1];
    imu.angular_velocity.z = state.gyroscope[2];
    imu.linear_acceleration.x = state.accelerometer[0];
    imu.linear_acceleration.y = state.accelerometer[1];
    imu.linear_acceleration.z = state.accelerometer[2];
    imu_pub_->publish(imu);

    // В штатной походке 500 Гц не нужны: суставы публикуются с частотой не выше 50 Гц.
    if (states_ % 10 == 0) {
      sensor_msgs::msg::JointState joints;
      joints.header.stamp = stamp;
      for (std::size_t index = 0; index < JOINT_NAMES.size(); ++index) {
        joints.name.emplace_back(JOINT_NAMES[index]);
        joints.position.push_back(state.motors[index].q);
        joints.velocity.push_back(state.motors[index].dq);
        joints.effort.push_back(state.motors[index].tau_est);
      }
      joint_pub_->publish(joints);
    }
  }

  void publish_status()
  {
    const double now = seconds_since_start();
    const auto & velocity = governor_.velocity();
    char text[512];
    std::string state = "no HighState";
    if (state_time_) {
      const double age = now - *state_time_;
      char buffer[128];
      std::snprintf(buffer, sizeof(buffer), "%s HighState %.0f ms ago, robot mode %u, battery %u%%",
        age <= state_timeout_ ? "fresh" : "STALE", age * 1000.0, state_.mode, state_.battery_soc);
      state = buffer;
    }
    std::snprintf(
      text, sizeof(text),
      "%s | phase %s%s | sent mode %u vx %.2f vy %.2f wz %.2f | %s | states %lu bad %lu",
      enable_motion_ ? "motion" : "dry-run", phase_name(governor_.phase()),
      governor_.stopped() ? " (STOP latched)" : "", static_cast<unsigned>(last_command_.mode),
      velocity.forward, velocity.lateral, velocity.yaw_rate, state.c_str(),
      static_cast<unsigned long>(states_), static_cast<unsigned long>(bad_states_));
    std_msgs::msg::String message;
    message.data = text;
    status_pub_->publish(message);
    if (bad_states_ > 0 && last_error_ == DecodeError::Crc) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 10000,
        "HighState CRC mismatches: %lu. If every frame fails, restart with verify_state_crc:=false "
        "and report it in docs/go1-onsite-log.md", static_cast<unsigned long>(bad_states_));
    }
  }

  HighLevelGovernor governor_;
  bool enable_motion_ = false;
  bool verify_crc_ = true;
  bool publish_tf_ = true;
  double state_timeout_ = 0.1;
  std::string odom_frame_;
  std::string base_frame_;
  std::unique_ptr<UdpLink> link_;
  freedog::HighCommand last_command_;
  HighStateFrame state_;
  std::optional<double> state_time_;
  std::uint64_t states_ = 0;
  std::uint64_t bad_states_ = 0;
  DecodeError last_error_ = DecodeError::None;

  rclcpp::Subscription<Twist>::SharedPtr command_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  std::vector<rclcpp::Service<Trigger>::SharedPtr> services_;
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
    rclcpp::spin(std::make_shared<go1_hardware::HighLevelDriver>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("go1_highlevel_driver"), "%s", error.what());
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
