#!/usr/bin/env bash
# Выполняется внутри dustynv/ros:humble-pytorch-l4t-r32.7.1 (уже есть на Jetson, ROS 2 Humble, gcc 7.5).
# Собирает unitree_go и go1_hardware в /ws (на хосте ~/robohack-ws) и прогоняет C++ тесты.
# /src — копия репозитория, /deps — unitree_go и Unitree SDK (tools/jetson_dusty_build.sh).
set -eo pipefail
source /opt/ros/humble/install/setup.bash
mkdir -p /ws/src
# unitree_go копируется один раз: повторная копия заново запускает долгую генерацию сообщений.
if [ ! -d /ws/src/unitree_go ]; then
  cp -r /deps/src/unitree_go /ws/src/
  if ! ros2 pkg prefix rosidl_generator_dds_idl >/dev/null 2>&1; then
    echo "rosidl_generator_dds_idl нет: убираем из unitree_go генерацию IDL для Connext, на ROS 2 не влияет"
    sed -i -e '/find_package(rosidl_generator_dds_idl/d' -e '/^rosidl_generate_dds_interfaces(/,/^)/d'       -e '/^add_dependencies(/,/^)/d' /ws/src/unitree_go/CMakeLists.txt
  fi
fi
# -p сохраняет время изменения: пересобирается только изменённое.
rm -rf /ws/src/go1_hardware /ws/src/go1_locomotion
cp -rp /src/src/go1_hardware /src/src/go1_locomotion /ws/src/
touch /ws/src/go1_locomotion/COLCON_IGNORE
cd /ws
MAKEFLAGS=-j2 colcon build --merge-install --packages-select unitree_go go1_hardware \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DGO1_UNITREE_SDK_DIR=/deps/unitree_legged_sdk -DBUILD_TESTING=OFF \
  --event-handlers console_direct+
ls -la install/lib/go1_hardware/
install/lib/go1_hardware/freedog_wire_test
install/lib/go1_hardware/highlevel_governor_test
install/lib/go1_hardware/lowlevel_session_test
install/lib/go1_hardware/task1_scenario_test
echo "DUSTY BUILD OK"
