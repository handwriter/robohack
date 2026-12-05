# Задание № 2 (лабиринт): что есть на роботе и с чего начать

Состояние на 5 декабря 2026, около 15:20 МСК. Ничего из этого ещё не запускалось на роботе.

## Что подключено к головному Jetson

| Устройство | Как определено | Доступ `team1` |
| --- | --- | --- |
| Камера глубины Intel RealSense D435 | USB `8086:0b07`, узлы `/dev/video0…2` с именем `Intel(R) RealSense(TM) Depth Ca…` | группа `video` есть |
| Скорее всего лидар RPLIDAR | UART-мост Silicon Labs CP2102 (`10c4:ea60`) на `/dev/ttyUSB0`, такой стоит у RPLIDAR A1/A2. Модель уточнить на роботе | группа `dialout` есть |

В контейнер устройства передаются без `--privileged`: `--device /dev/ttyUSB0 --group-add dialout`, для камеры — `--device /dev/video0` и т. д. с `--group-add video`. librealsense через USB (бэкенд RSUSB) работает без патчей ядра L4T.

## Что есть в образе `dustynv/ros:humble-pytorch-l4t-r32.7.1`

Из нужного для задания № 2 — только `image_transport`, `compressed_image_transport`, `compressed_depth_image_transport`, `v4l2_camera`. Нет `slam_toolbox`, `nav2`, `rplidar_ros` и `sllidar_ros2`, `realsense2_camera`, `depthimage_to_laserscan`. Ставить через `apt` в этот образ нельзя (Ubuntu 18.04, ROS собран из исходников), остаётся сборка из исходников на Jetson. Интернет у робота медленный, исходники лучше скачивать на ноутбуке и копировать, как в `tools/fetch_go1_deps.sh`.

У организаторов есть образ с драйвером камер `unitree_go1_hackathon/extra-humble-jetson-camera:v1.0.0` (1,2 ГБ, на Jetson не скачан, см. журнал).

## Что уже готово у нас

`go1_highlevel_driver` — штатная походка Unitree (в задании № 2 разрешена): `/cmd_vel` → движение, публикует `/odom`, TF `odom → base_link`, `/imu/data`, `/joint_states`. Ограничения скорости и ускорения, тайм-аут команды 0,3 с, сервисы `stop`, `resume`, `stand_down`, `stand_up`. Запуск: `bash tools/go1_run.sh high` (пробный режим, роботу ничего не шлёт), `high enable_motion:=true` — робот ходит. Описание — в [go1-drivers.md](go1-drivers.md).

## Предлагаемый план

Jetson Nano слабый, поэтому на нём только драйверы, а SLAM и навигация — на ноутбуке участника (x86, ROS 2 Humble, `slam_toolbox` и `nav2` ставятся через `apt`):

1. **Драйвер лидара на Jetson.** Собрать `sllidar_ros2` (или `rplidar_ros`, ветка `ros2`) из исходников в `~/robohack-ws` тем же способом, что `go1_hardware`. Публикует `/scan`. Добавить статический TF `base_link → laser` с замеренным положением лидара на роботе.
2. **Связь с ноутбуком.** Запускать узлы с `ROS_LOCALHOST_ONLY=0` и тем же `ROS_DOMAIN_ID`, что на ноутбуке (по умолчанию в `go1_run.sh` — 31). Проверить, что `/scan` и `/odom` доходят по Wi‑Fi `robot3` с приемлемой частотой.
3. **Карта.** На ноутбуке `slam_toolbox` (онлайн, асинхронный) по `/scan` и `/odom`, робот ведём вручную штатной походкой через `/cmd_vel` (`teleop_twist_keyboard`). Сохранить карту.
4. **Навигация.** `nav2` с сохранённой картой, ограничения скорости в `go1_highlevel_driver` уже стоят (0,6 м/с вперёд, 0,6 рад/с).
5. Камера RealSense — по необходимости: `depthimage_to_laserscan` как запасной `/scan` или для препятствий ниже плоскости лидара.

Модель лабиринта, по словам участника: [Sketchfab](https://sketchfab.com/3d-models/labyrinth-a54fca50f16e4d918e8a9bec56734098).

Риски: задержки Wi‑Fi (связь ноутбука с Jetson сегодня несколько раз пропадала на 1–2 минуты), одометрия штатной походки с проскальзыванием, общий робот с `team2`.
