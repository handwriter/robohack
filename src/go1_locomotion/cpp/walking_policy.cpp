#include "walking_policy.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>

namespace go1_locomotion
{
namespace
{

constexpr double PI = 3.14159265358979323846;
constexpr double LEG_LENGTH = 0.213;
constexpr Vector3 HOME{0., 0.9, -1.8};
constexpr Vector3 SPEED_LIMITS{0.6, 0.3, 0.8};
constexpr std::array<double, 4> SIDE{-1., 1., -1., 1.};
constexpr std::array<double, 4> FRONT{1., 1., -1., -1.};
constexpr std::array<double, 4> PHASE_OFFSETS{0., 0.5, 0.5, 0.};

template<typename Array>
bool all_finite(const Array & values)
{
  return std::all_of(values.begin(), values.end(), [](double value) {
    return std::isfinite(value);
  });
}

double wrap_angle(double angle)
{
  const double wrapped = std::fmod(angle + PI, 2 * PI);
  return (wrapped < 0 ? wrapped + 2 * PI : wrapped) - PI;
}

Vector3 orientation(const std::array<double, 4> & quat)
{
  const double norm = std::sqrt(std::inner_product(quat.begin(), quat.end(), quat.begin(), 0.));
  if (!std::isfinite(norm) || norm == 0) {
    throw std::invalid_argument("invalid T3 quaternion");
  }
  const double w = quat[0] / norm;
  const double x = quat[1] / norm;
  const double y = quat[2] / norm;
  const double z = quat[3] / norm;
  return {
    std::atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
    std::asin(std::clamp(2 * (w * y - z * x), -1., 1.)),
    std::atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
  };
}

Vector3 inverse_kinematics(double x, double y, double z, double out)
{
  const double sagittal_z = -std::sqrt(std::max(y * y + z * z - out * out, 0.025 * 0.025));
  const double hip = std::atan2(z, y) - std::atan2(sagittal_z, out);
  const double cosine =
    (x * x + sagittal_z * sagittal_z) / (2 * LEG_LENGTH * LEG_LENGTH) - 1;
  const double calf = -std::acos(std::clamp(cosine, -0.98, 0.65));
  const double thigh = std::atan2(-x, -sagittal_z) - calf / 2;
  return {hip, thigh, calf};
}

}  // namespace

WalkingPolicy::WalkingPolicy(PolicyParameters parameters) : parameters_(parameters)
{
  const auto & p = parameters_;
  if (!all_finite(std::array{
    p.frequency_hz, p.stance_fraction, p.leg_extension_m, p.fore_aft_bias_m, p.rear_front_bias_m,
    p.step_gain, p.swing_height_m, p.stance_depth_m, p.stance_width_m, p.roll_feedback,
    p.pitch_feedback, p.roll_rate_feedback, p.pitch_rate_feedback, p.kp, p.kd,
    p.swing_velocity_ff, p.yaw_feedback, p.yaw_rate_feedback}) ||
    p.frequency_hz <= 0 || p.stance_fraction <= 0 || p.stance_fraction >= 1)
  {
    throw std::invalid_argument("invalid decoded T3 parameters");
  }
}

void WalkingPolicy::reset()
{
  phase_ = 0;
  ramp_ = 0;
  velocity_.fill(0);
  yaw_target_.reset();
  last_q_.reset();
  last_dq_.fill(0);
}

MotorTargets WalkingPolicy::step(double dt, const Observation & state, const Vector3 & velocity)
{
  if (!std::isfinite(dt) || dt <= 0 || !all_finite(state.q) || !all_finite(state.dq) ||
    !all_finite(state.gyro) || !all_finite(velocity))
  {
    throw std::invalid_argument("invalid T3 observation, velocity or time step");
  }
  dt = std::clamp(dt, 0.001, MAX_DT);
  const auto & p = parameters_;
  const auto [roll, pitch, yaw] = orientation(state.quaternion);
  if (!last_q_) {
    last_q_.emplace();
    for (std::size_t joint = 0; joint < state.q.size(); ++joint) {
      const auto home = HOME[joint % HOME.size()];
      (*last_q_)[joint] = std::clamp(state.q[joint], home - 0.6, home + 0.6);
    }
  }
  const bool active = std::any_of(velocity.begin(), velocity.end(), [](double value) {
    return std::abs(value) > 0.025;
  });
  const double smoothing = std::min(dt / 0.15, 1.);
  for (std::size_t axis = 0; axis < velocity.size(); ++axis) {
    const double limit = SPEED_LIMITS[axis];
    const double requested = std::clamp(velocity[axis], -limit, limit);
    velocity_[axis] += smoothing * (requested - velocity_[axis]);
  }
  ramp_ = std::clamp(ramp_ + dt * (active ? 2.5 : -2.5), 0., 1.);
  if (yaw_target_ && ramp_ != 0) {
    yaw_target_ = wrap_angle(*yaw_target_ + velocity_[2] * dt);
  } else {
    yaw_target_ = yaw;
  }
  phase_ = ramp_ == 0 ? 0. : std::fmod(phase_ + dt * p.frequency_hz, 1.);

  const double yaw_rate = std::clamp(
    p.yaw_feedback * wrap_angle(*yaw_target_ - yaw) + velocity_[2] -
    p.yaw_rate_feedback * state.gyro[2], -1., 1.);
  const double roll_term =
    std::clamp(p.roll_feedback * roll + p.roll_rate_feedback * state.gyro[0], -0.09, 0.09);
  const double pitch_term =
    std::clamp(p.pitch_feedback * pitch + p.pitch_rate_feedback * state.gyro[1], -0.09, 0.09);
  MotorTargets targets;
  targets.kp = p.kp;
  targets.kd = p.kd;

  for (std::size_t leg = 0; leg < SIDE.size(); ++leg) {
    const double side = SIDE[leg];
    const double front = FRONT[leg];
    const double out = 0.08 * side;
    const double vx = velocity_[0] - yaw_rate * (0.04675 * side + out);
    const double vy = velocity_[1] + yaw_rate * (0.1881 * front);
    const double phase = std::fmod(phase_ + PHASE_OFFSETS[leg], 1.);
    const bool stance = phase < p.stance_fraction;
    const double u = stance ? phase / p.stance_fraction :
      (phase - p.stance_fraction) / (1 - p.stance_fraction);
    const double stroke = (stance ? 0.5 - u : -0.5 + u * u * (3 - 2 * u)) *
      p.stance_fraction * p.step_gain / p.frequency_hz;
    const double sine = std::sin(PI * u);
    const double vertical = stance ? -p.stance_depth_m * sine : p.swing_height_m * sine * sine;
    const double x = p.fore_aft_bias_m + front * p.rear_front_bias_m + ramp_ * vx * stroke;
    const double y = out + side * p.stance_width_m + ramp_ * vy * stroke;
    const double z = -p.leg_extension_m + ramp_ * vertical + side * roll_term - front * pitch_term;
    const auto angles = inverse_kinematics(x, y, z, out);
    for (std::size_t joint = 0; joint < angles.size(); ++joint) {
      const std::size_t index = leg * angles.size() + joint;
      const double previous_q = (*last_q_)[index];
      const double target = previous_q + std::clamp(angles[joint] - previous_q, -11 * dt, 11 * dt);
      const double target_dq = std::clamp((target - previous_q) / dt, -12., 12.);
      auto & filtered_dq = last_dq_[index];
      filtered_dq += std::min(dt / 0.022, 1.) * (target_dq - filtered_dq);
      const double sign = filtered_dq < 0 ? -1. : 1.;
      const double measured = std::clamp(state.dq[index] * sign, 0., std::abs(filtered_dq));
      targets.q[index] = target;
      targets.dq[index] = p.swing_velocity_ff * (filtered_dq - sign * measured);
    }
  }
  last_q_ = targets.q;
  return targets;
}

}  // namespace go1_locomotion
