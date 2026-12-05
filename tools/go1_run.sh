#!/usr/bin/env bash
# Запуск узлов go1_hardware на головном Jetson из сборки ~/robohack-ws (tools/jetson_dusty_build.sh)
# в образе dustynv/ros:humble-pytorch-l4t-r32.7.1. Каждый вызов — отдельный контейнер в своём терминале.
#
#   bash tools/go1_run.sh tests                 # C++ тесты, к роботу не обращается
#   bash tools/go1_run.sh telemetry             # только приём LowState -> /lowstate
#   bash tools/go1_run.sh low [аргументы launch] # низкоуровневый драйвер, по умолчанию только слушает
#   bash tools/go1_run.sh high [аргументы launch]# драйвер штатной походки (не для задания № 1)
#   bash tools/go1_run.sh t3 [-p имя:=значение]  # походка T3, по умолчанию без отправки в /lowcmd_bare
#   bash tools/go1_run.sh task1 [-p ...]         # сценарий задания № 1 -> /cmd_vel
#   bash tools/go1_run.sh stop                   # явная остановка сценария: нулевая команда, стойка
#   bash tools/go1_run.sh record                 # запись топиков в ~/robohack-bags
#   bash tools/go1_run.sh fake [с] [мин]         # имитатор контроллера на 127.0.0.1 (стенд, tools/go1_bench.sh)
#   bash tools/go1_run.sh ros2 topic echo /lowstate
#
# ROS_DOMAIN_ID по умолчанию 31 и ROS_LOCALHOST_ONLY=1: граф виден только на этом Jetson и не
# пересекается с team2 и чужими ноутбуками. Назначенный организаторами домен: ROS_DOMAIN_ID=<N>.
# Управление с ноутбука по Wi‑Fi: ROS_LOCALHOST_ONLY=0 и тот же домен на ноутбуке.
set -euo pipefail
IMAGE="${GO1_IMAGE:-dustynv/ros:humble-pytorch-l4t-r32.7.1}"
WS="${GO1_WS:-$HOME/robohack-ws}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-31}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
role="${1:-help}"
[ $# -gt 0 ] && shift
case "$role" in
  tests)
    cmd=(bash -c 'for t in freedog_wire_test highlevel_governor_test lowlevel_session_test task1_scenario_test; do /ws/install/lib/go1_hardware/$t || exit 1; done; echo "ALL TESTS PASSED"') ;;
  telemetry) cmd=(ros2 run go1_hardware go1_telemetry --ros-args "$@") ;;
  low)       cmd=(ros2 launch go1_hardware lowlevel_driver.launch.py "$@") ;;
  high)      cmd=(ros2 launch go1_hardware highlevel_driver.launch.py "$@") ;;
  t3)        cmd=(ros2 run go1_hardware go1_t3_preview --ros-args "$@") ;;
  task1)     cmd=(ros2 run go1_hardware go1_task1_scenario --ros-args "$@") ;;
  stop)      cmd=(ros2 service call /go1_task1_scenario/stop std_srvs/srv/Trigger) ;;
  record)
    mkdir -p "$HOME/robohack-bags"
    cmd=(ros2 bag record -o "/bags/go1_$(date +%Y%m%d_%H%M%S)" /lowstate /lowcmd_bare /cmd_vel
      /go1_lowlevel_driver/status /go1_t3_preview/status /go1_t3_preview/targets
      /go1_task1_scenario/phase "$@") ;;
  fake)      cmd=(/ws/install/lib/go1_hardware/go1_fake_controller "$@") ;;
  ros2|bash) cmd=("$role" "$@") ;;
  *)
    sed -n '2,20p' "$0"; exit 2 ;;
esac
mkdir -p "$HOME/robohack-bags"
tty=(-i)
[ -t 0 ] && tty+=(-t)
exec docker run --rm "${tty[@]}" --init --network host --runtime runc \
  --user "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_HOME=/tmp/ros -e ROS_LOG_DIR=/tmp/ros/log \
  -e ROS_DOMAIN_ID -e ROS_LOCALHOST_ONLY \
  -v "$WS:/ws:ro" -v "$HOME/robohack-bags:/bags" \
  --name "team1-go1-$role-$$" "$IMAGE" \
  bash -c 'source /opt/ros/humble/install/setup.bash && source /ws/install/local_setup.bash && exec "$@"' -- "${cmd[@]}"
