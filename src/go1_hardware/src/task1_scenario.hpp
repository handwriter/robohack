#pragma once

// Сценарий очного задания № 1 для походки T3: прямая, остановка, разворот на месте, дуга
// до уровня стартовой линии, стойка. Только расчёт команд /cmd_vel по времени, без ROS.
//
// Особенности T3 (go1_locomotion/policy.py), на которые опирается расчёт:
// - команда ограничивается vx ±0,6 м/с, vy ±0,3 м/с, wz ±0,8 рад/с;
// - при |команде| ≤ 0,025 шаг затухает за 0,4 с, робот переходит в стойку;
// - курс держится обратной связью по интегралу команды wz, поэтому разворот на угол A
//   задаётся как wz · t = A.

#include <cstddef>
#include <string>
#include <vector>

namespace go1_hardware
{

struct Task1Params
{
  double start_hold = 4.0;         // с стойки до первого движения: нарастание Kp в T3 — 3 с
  double pause = 2.0;              // с остановки между элементами
  double straight_distance = 3.0;  // м
  double straight_speed = 0.4;     // м/с, выбранная скорость T3
  double turn_angle = 3.14159265358979323846;  // рад
  double turn_rate = 0.6;          // рад/с, знак — направление (+ против часовой, влево)
  double arc_radius = 3.5;         // м, по ТЗ 3–4 м
  double arc_speed = 0.35;         // м/с, wz = arc_speed / arc_radius
  double arc_forward = 3.0;        // м до уровня стартовой линии вдоль направления после разворота
  int arc_direction = 1;           // +1 дуга влево, −1 вправо
};

struct Segment
{
  std::string name;
  double duration = 0.0;  // с; отрицательное — бесконечно (финальная стойка)
  double vx = 0.0;
  double wz = 0.0;
};

// phases — подмножество {"straight", "turn", "arc"} в порядке выполнения; пустой список — все три.
// Между элементами вставляются остановки, в начале — стойка, в конце — стойка final_hold секунд
// (≤ 0 — до остановки узла). Возвращает пустой список и причину, если параметры вне допусков.
std::vector<Segment> build_task1(
  const Task1Params & params, const std::vector<std::string> & phases, double final_hold,
  std::string * error);

struct ScenarioSample
{
  std::size_t index = 0;  // номер текущего сегмента
  double vx = 0.0;
  double wz = 0.0;
  bool finished = false;  // все сегменты пройдены (возможно только при конечной финальной стойке)
};

ScenarioSample sample_task1(const std::vector<Segment> & segments, double elapsed);

}  // namespace go1_hardware
