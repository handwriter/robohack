#pragma once

#include <array>
#include <optional>

namespace go1_locomotion
{

constexpr double CONTROL_PERIOD = 0.006;
constexpr double MAX_DT = 0.04;
using Vector3 = std::array<double, 3>;
using JointVector = std::array<double, 12>;

struct PolicyParameters
{
  double frequency_hz;
  double stance_fraction;
  double leg_extension_m;
  double fore_aft_bias_m;
  double rear_front_bias_m;
  double step_gain;
  double swing_height_m;
  double stance_depth_m;
  double stance_width_m;
  double roll_feedback;
  double pitch_feedback;
  double roll_rate_feedback;
  double pitch_rate_feedback;
  double kp;
  double kd;
  double swing_velocity_ff;
  double yaw_feedback;
  double yaw_rate_feedback;
};

struct Observation
{
  JointVector q;
  JointVector dq;
  std::array<double, 4> quaternion;
  Vector3 gyro;
};

struct MotorTargets
{
  JointVector q{};
  JointVector dq{};
  JointVector tau{};
  double kp{};
  double kd{};
};

class WalkingPolicy
{
public:
  explicit WalkingPolicy(PolicyParameters parameters);
  void reset();
  MotorTargets step(double dt, const Observation & state, const Vector3 & velocity);

private:
  const PolicyParameters parameters_;
  double phase_ = 0;
  double ramp_ = 0;
  Vector3 velocity_{};
  std::optional<double> yaw_target_;
  std::optional<JointVector> last_q_;
  JointVector last_dq_{};
};

}  // namespace go1_locomotion
