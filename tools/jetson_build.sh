#!/usr/bin/env bash
# Сборка образа драйвера Go1 прямо на головном Jetson и тесты на синтетических данных.
# Робот не затрагивается: тестовый контейнер запускается с --network none и видит только loopback.
#
# Запуск из корня копии репозитория на Jetson:
#   bash tools/jetson_build.sh            # скачать базу, собрать, прогнать тесты
#   SKIP_PULL=1 bash tools/jetson_build.sh
set -euo pipefail
cd "$(dirname "$0")/.."

BASE_IMAGE="${BASE_IMAGE:-registry.cookcloud.ru/base_images/ros2-base-humble-arm64:v1.0.1}"
# Docker на Jetson общий для двух команд, поэтому имя образа с префиксом команды.
TAG="${TAG:-team1/robohack-go1:telemetry}"

stamp() { date '+%F %T'; }

if [ -z "${SKIP_PULL:-}" ]; then
    echo "[$(stamp)] pull $BASE_IMAGE"
    docker pull "$BASE_IMAGE"
fi

echo "[$(stamp)] build $TAG"
start=$(date +%s)
DOCKER_BUILDKIT=1 docker build --progress=plain -f Dockerfile.go1 \
    --build-arg BASE_IMAGE="$BASE_IMAGE" -t "$TAG" .
echo "[$(stamp)] build done in $(( $(date +%s) - start )) s"
docker image ls "$TAG"

echo "[$(stamp)] tests (--network none)"
docker run --rm --runtime runc --network none -e ROS_LOCALHOST_ONLY=1 \
    -v "$PWD/src/go1_hardware/test:/tmp/hardware-tests:ro" \
    "$TAG" /bin/bash -c \
    'python3 /tmp/hardware-tests/loopback.py && python3 /tmp/hardware-tests/preview.py'
echo "[$(stamp)] ALL TESTS PASSED"
