#include "task1_scenario.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace
{

int failures = 0;

void check(bool condition, const char * what)
{
  if (!condition) {
    std::printf("FAIL: %s\n", what);
    ++failures;
  }
}

bool near(double a, double b, double tolerance = 1e-9)
{
  return std::abs(a - b) <= tolerance;
}

}  // namespace

int main()
{
  using go1_hardware::Task1Params;
  std::string error;
  Task1Params params;
  const auto plan = go1_hardware::build_task1(params, {}, 0.0, &error);
  check(error.empty(), "default plan is valid");
  check(plan.size() == 7, "stand, straight, stop, turn, stop, arc, hold");
  if (plan.size() == 7) {
    check(plan[1].name == "straight" && near(plan[1].duration, 7.5) && near(plan[1].vx, 0.4),
      "straight 3 m at 0.4 m/s takes 7.5 s");
    check(plan[3].name == "turn" && near(plan[3].wz * plan[3].duration, 3.14159265358979323846) && plan[3].vx == 0.0,
      "turn integrates to pi with zero linear speed");
    const double rate = plan[5].wz;
    check(near(plan[5].vx / rate, 3.5), "arc radius v / w is 3.5 m");
    check(near(3.5 * std::sin(rate * plan[5].duration), 3.0, 1e-9),
      "arc reaches the start line level 3 m ahead");
    check(plan[6].duration < 0.0, "final hold lasts until the node stops");
  }

  // Профиль по времени: стойка, затем прямая, в конце бесконечная стойка.
  auto s = go1_hardware::sample_task1(plan, 1.0);
  check(s.index == 0 && s.vx == 0.0 && s.wz == 0.0, "zero command during start hold");
  s = go1_hardware::sample_task1(plan, 4.5);
  check(s.index == 1 && near(s.vx, 0.4), "straight after start hold");
  s = go1_hardware::sample_task1(plan, 1e6);
  check(s.index == 6 && !s.finished && s.vx == 0.0 && s.wz == 0.0, "hold forever");

  const auto finite = go1_hardware::build_task1(params, {"turn"}, 5.0, &error);
  check(finite.size() == 3 && finite[1].name == "turn", "single element rehearsal");
  check(go1_hardware::sample_task1(finite, 1e3).finished, "finite hold finishes");

  Task1Params bad = params;
  bad.arc_radius = 2.0;
  check(go1_hardware::build_task1(bad, {"arc"}, 0.0, &error).empty() && !error.empty(),
    "radius outside 3..4 m is rejected");
  bad = params;
  bad.straight_speed = 0.9;
  check(go1_hardware::build_task1(bad, {}, 0.0, &error).empty(), "speed above T3 limit rejected");
  bad = params;
  bad.turn_rate = std::nan("");
  check(go1_hardware::build_task1(bad, {}, 0.0, &error).empty(), "NaN rejected");
  check(go1_hardware::build_task1(params, {"jump"}, 0.0, &error).empty(), "unknown phase rejected");

  if (failures == 0) {
    std::printf("task1_scenario_test: all checks passed\n");
    return EXIT_SUCCESS;
  }
  return EXIT_FAILURE;
}
