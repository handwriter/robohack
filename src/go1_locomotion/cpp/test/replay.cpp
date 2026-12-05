#include "walking_policy.hpp"

#include <iomanip>
#include <iostream>
#include <limits>
#include <string>

namespace
{

template<typename Array>
bool read_values(Array & values)
{
  for (auto & value : values) {
    if (!(std::cin >> value)) {
      return false;
    }
  }
  return true;
}

template<typename Array>
void write_values(const Array & values)
{
  for (const auto value : values) {
    std::cout << value << ' ';
  }
}

}  // namespace

int main()
{
  using namespace go1_locomotion;
  PolicyParameters p{};
  if (!(std::cin >> p.frequency_hz >> p.stance_fraction >> p.leg_extension_m >>
    p.fore_aft_bias_m >> p.rear_front_bias_m >> p.step_gain >> p.swing_height_m >>
    p.stance_depth_m >> p.stance_width_m >> p.roll_feedback >> p.pitch_feedback >>
    p.roll_rate_feedback >> p.pitch_rate_feedback >> p.kp >> p.kd >> p.swing_velocity_ff >>
    p.yaw_feedback >> p.yaw_rate_feedback))
  {
    std::cerr << "Expected decoded policy parameters\n";
    return 1;
  }

  WalkingPolicy policy(p);
  std::cout << std::setprecision(std::numeric_limits<double>::max_digits10);
  for (std::string event; std::cin >> event;) {
    if (event == "reset") {
      policy.reset();
      continue;
    }
    double dt{};
    Observation observation{};
    Vector3 velocity{};
    if (event != "step" || !(std::cin >> dt) ||
      !read_values(observation.q) || !read_values(observation.dq) ||
      !read_values(observation.quaternion) || !read_values(observation.gyro) ||
      !read_values(velocity))
    {
      std::cerr << "Invalid replay step\n";
      return 1;
    }
    const auto targets = policy.step(dt, observation, velocity);
    write_values(targets.q);
    write_values(targets.dq);
    write_values(targets.tau);
    std::cout << targets.kp << ' ' << targets.kd << '\n';
  }
}
