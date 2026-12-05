#!/usr/bin/env bash
# Ставит сборку образа в фон на Jetson: дожидается текущего docker pull базового образа,
# затем запускает tools/jetson_build.sh. Лог — ~/robohack-logs/build.log. Обрыв SSH сборку не прерывает.
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p ~/robohack-logs
BASE_IMAGE="${BASE_IMAGE:-registry.cookcloud.ru/base_images/ros2-base-humble-arm64:v1.0.1}"
pull_pids=$(pgrep -x docker -a | awk -v image="$BASE_IMAGE" '$0 ~ "pull " image {print $1}' || true)

nohup bash -c '
  for pid in '"${pull_pids}"'; do
    while kill -0 "$pid" 2>/dev/null; do sleep 5; done
  done
  if docker image inspect "'"$BASE_IMAGE"'" >/dev/null 2>&1; then
    SKIP_PULL=1 bash tools/jetson_build.sh
  else
    bash tools/jetson_build.sh
  fi
  echo "EXIT=$?"
' > ~/robohack-logs/build.log 2>&1 < /dev/null &
echo "build queued (waiting for pull: ${pull_pids:-none}), log: ~/robohack-logs/build.log"
