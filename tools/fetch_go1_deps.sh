#!/usr/bin/env bash
# На ноутбуке: скачивает закреплённые unitree_go (unitree_ros2 668d1ec) и Unitree SDK (4539a6c)
# и копирует на Jetson в ~/robohack-deps для tools/jetson_dusty_build.sh. Хост ssh — go1.
set -euo pipefail
HOST="${1:-go1}"
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT
fetch() {
  git init -q "$work/$1"
  git -C "$work/$1" fetch -q --depth 1 "$2" "$3"
  git -C "$work/$1" checkout -q FETCH_HEAD
}
fetch unitree_ros2 https://github.com/unitreerobotics/unitree_ros2.git 668d1ec5a05d1c38d3306bdca7d59f2ba3581a88
fetch unitree_legged_sdk https://github.com/unitreerobotics/unitree_legged_sdk.git 4539a6c10dfbc9781cea6fcb7d51bc6ddc6f71e1
mkdir -p "$work/deps/src" "$work/deps/unitree_legged_sdk/lib/cpp"
cp -r "$work/unitree_ros2/cyclonedds_ws/src/unitree/unitree_go" "$work/deps/src/"
cp -r "$work/unitree_legged_sdk/include" "$work/unitree_legged_sdk/LICENSE" "$work/deps/unitree_legged_sdk/"
cp -r "$work/unitree_legged_sdk/lib/cpp/arm64" "$work/deps/unitree_legged_sdk/lib/cpp/"
tar -czf - -C "$work/deps" . | ssh "$HOST" 'mkdir -p ~/robohack-deps && tar -xzf - -C ~/robohack-deps'
echo "готово: $HOST:~/robohack-deps"
