#include "task1_scenario.hpp"

#include <cmath>

namespace go1_hardware
{
namespace
{

bool fail(std::string * error, const char * reason)
{
  if (error) {
    *error = reason;
  }
  return false;
}

bool finite_all(const Task1Params & p)
{
  for (const double v : {p.start_hold, p.pause, p.straight_distance, p.straight_speed,
      p.turn_angle, p.turn_rate, p.arc_radius, p.arc_speed, p.arc_forward})
  {
    if (!std::isfinite(v)) {
      return false;
    }
  }
  return true;
}

}  // namespace

std::vector<Segment> build_task1(
  const Task1Params & p, const std::vector<std::string> & phases, double final_hold,
  std::string * error)
{
  std::vector<Segment> plan;
  if (!finite_all(p) || !std::isfinite(final_hold)) {
    fail(error, "parameters must be finite");
    return {};
  }
  if (p.start_hold < 0.0 || p.start_hold > 30.0 || p.pause < 0.5 || p.pause > 30.0) {
    fail(error, "start_hold must be 0..30 s, pause 0.5..30 s");
    return {};
  }
  const std::vector<std::string> order =
    phases.empty() ? std::vector<std::string>{"straight", "turn", "arc"} : phases;

  plan.push_back({"stand", p.start_hold, 0.0, 0.0});
  bool first = true;
  for (const auto & phase : order) {
    if (!first) {
      plan.push_back({"stop", p.pause, 0.0, 0.0});
    }
    first = false;
    if (phase == "straight") {
      if (p.straight_speed < 0.1 || p.straight_speed > 0.6 ||
        p.straight_distance <= 0.0 || p.straight_distance > 5.0)
      {
        fail(error, "straight_speed must be 0.1..0.6 m/s, straight_distance 0..5 m");
        return {};
      }
      plan.push_back({"straight", p.straight_distance / p.straight_speed, p.straight_speed, 0.0});
    } else if (phase == "turn") {
      const double rate = std::abs(p.turn_rate);
      if (rate < 0.2 || rate > 0.8 || p.turn_angle <= 0.0 || p.turn_angle > 6.3) {
        fail(error, "|turn_rate| must be 0.2..0.8 rad/s, turn_angle 0..6.3 rad");
        return {};
      }
      plan.push_back({"turn", p.turn_angle / rate, 0.0, p.turn_rate});
    } else if (phase == "arc") {
      if (p.arc_radius < 3.0 || p.arc_radius > 4.0) {
        fail(error, "arc_radius must be 3..4 m");
        return {};
      }
      if (p.arc_speed < 0.1 || p.arc_speed > 0.6) {
        fail(error, "arc_speed must be 0.1..0.6 m/s");
        return {};
      }
      if (p.arc_forward <= 0.0 || p.arc_forward > p.arc_radius) {
        fail(error, "arc_forward must be 0..arc_radius m");
        return {};
      }
      if (p.arc_direction != 1 && p.arc_direction != -1) {
        fail(error, "arc_direction must be 1 or -1");
        return {};
      }
      const double rate = p.arc_speed / p.arc_radius;
      const double angle = std::asin(p.arc_forward / p.arc_radius);
      plan.push_back({"arc", angle / rate, p.arc_speed, p.arc_direction * rate});
    } else {
      fail(error, "unknown phase (use straight, turn, arc)");
      return {};
    }
  }
  plan.push_back({"hold", final_hold > 0.0 ? final_hold : -1.0, 0.0, 0.0});
  if (error) {
    error->clear();
  }
  return plan;
}

ScenarioSample sample_task1(const std::vector<Segment> & segments, double elapsed)
{
  ScenarioSample out;
  double start = 0.0;
  for (std::size_t i = 0; i < segments.size(); ++i) {
    const auto & segment = segments[i];
    if (segment.duration < 0.0 || elapsed < start + segment.duration) {
      out.index = i;
      out.vx = segment.vx;
      out.wz = segment.wz;
      return out;
    }
    start += segment.duration;
  }
  out.index = segments.empty() ? 0 : segments.size() - 1;
  out.finished = true;
  return out;
}

}  // namespace go1_hardware
