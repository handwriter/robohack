#!/usr/bin/env bash
# Стенд без робота: сценарий -> T3 -> драйвер -> LowCmd на имитатор контроллера. Всё только на 127.0.0.1:
# драйвер шлёт на 127.0.0.1:8007, имитатор отвечает LowState на 127.0.0.1:8090. До робота пакеты не доходят.
# Проверяет стыковку узлов: свежесть LowState, tick, Kp и Kd T3, оболочку суставов, защиту Unitree, CRC.
#
#   bash tools/go1_bench.sh        # около 50 с, логи в ~/robohack-logs/bench, в конце BENCH OK
set -uo pipefail
cd "$(dirname "$0")/.."
R=tools/go1_run.sh
LOG="$HOME/robohack-logs/bench"
mkdir -p "$LOG"
timeout 60 bash $R fake 45 1000 > "$LOG/fake.log" 2>&1 &
fake=$!
sleep 2
timeout 55 bash $R low enable_motion:=true local_ip:=127.0.0.1 peer_ip:=127.0.0.1 > "$LOG/low.log" 2>&1 &
timeout 55 bash $R t3 -p publish_lowcmd:=true > "$LOG/t3.log" 2>&1 &
sleep 10
timeout 40 bash $R task1 -p 'phases:=[straight,turn]' -p straight_distance:=1.2 \
  -p start_hold:=4.0 -p final_hold:=4.0 > "$LOG/task1.log" 2>&1
timeout 20 bash $R ros2 topic echo --once /go1_lowlevel_driver/status > "$LOG/status.log" 2>&1
wait "$fake"
code=$?
wait
echo "== имитатор контроллера"; cat "$LOG/fake.log"
echo "== сценарий"; grep -v multicast "$LOG/task1.log"
echo "== состояние драйвера"; grep -v multicast "$LOG/status.log"
echo "== драйвер"; grep -v multicast "$LOG/low.log" | tail -8
exit $code
