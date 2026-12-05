#!/usr/bin/env bash
# Сборка go1_hardware на головном Jetson без базового образа организаторов: в образе
# dustynv/ros:humble-pytorch-l4t-r32.7.1, который уже есть на плате. Результат — ~/robohack-ws,
# из него узлы запускает tools/go1_run.sh. Повторный запуск собирает только изменённое.
#
# Нужны ~/robohack (копия репозитория) и ~/robohack-deps: src/unitree_go из unitree_ros2 668d1ec
# и unitree_legged_sdk 4539a6c (include, lib/cpp/arm64, LICENSE). Их кладёт tools/fetch_go1_deps.sh
# с ноутбука: интернет у робота медленный.
set -euo pipefail
cd "$(dirname "$0")/.."
IMAGE="${GO1_IMAGE:-dustynv/ros:humble-pytorch-l4t-r32.7.1}"
DEPS="${GO1_DEPS:-$HOME/robohack-deps}"
WS="${GO1_WS:-$HOME/robohack-ws}"
test -d "$DEPS/src/unitree_go" && test -f "$DEPS/unitree_legged_sdk/lib/cpp/arm64/libunitree_legged_sdk.a" || {
  echo "нет $DEPS: запустите на ноутбуке tools/fetch_go1_deps.sh" >&2; exit 1; }
mkdir -p "$WS" ~/robohack-logs
docker run --rm --runtime runc --network none --user "$(id -u):$(id -g)" -e HOME=/tmp \
  --name team1-go1-build \
  -v "$PWD:/src:ro" -v "$DEPS:/deps:ro" -v "$PWD/tools/dusty:/scripts:ro" -v "$WS:/ws" \
  "$IMAGE" bash /scripts/build_in_container.sh 2>&1 | tee ~/robohack-logs/dusty-build.log
