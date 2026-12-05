# Очное задание № 1. Телеметрия Go1 и интерфейс T3

Узел `go1_hardware/go1_telemetry` написан на C++17 с `rclcpp` для головного Jetson Nano. Он принимает существующий поток UDP LowState и публикует его в ROS 2. Формат пакетов и проверка CRC перенесены из FreeDog. Драйвер телеметрии обходится без Python и нативного модуля `robot_interface`. [Исходники FreeDog](https://github.com/Urika000/free-dog-unitree-safety/tree/b91bb9d87c0e7d1e00c0c14c43b301fe324ca619/ucl)

## Контракт ROS 2

| Топик | Тип | Откуда и куда |
| --- | --- | --- |
| `/lowstate` | `unitree_go/msg/LowState` | Пассивный драйвер → походка T3 и запись телеметрии. QoS `BEST_EFFORT`, глубина 1 |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Оператор или сценарий → походка T3 |
| `/lowcmd_bare` | `unitree_go/msg/LowCmd` | Походка T3 → будущий драйвер команд |

Первые 12 записей `motor_state` идут в порядке `FR, FL, RR, RL`. В каждой лапе порядок суставов `hip, thigh, calf`. Угол `q` в рад, скорость `dq` и гироскоп в рад/с, кватернион IMU в порядке `w, x, y, z`. Соответствие осей и знаков на конкретном Go1 предстоит сверить с организаторами.

Драйвер по умолчанию опрашивает сокет с частотой 200 Гц и публикует последний пригодный кадр за опрос. Возраст кадра отсчитывается от получения пакета ядром Linux, допустимый максимум по умолчанию 20 мс. Дубликаты и обратный ход `tick` отбрасываются. После перезагрузки контроллера перезапустите приёмник для сброса его счётчика. В полях ROS без аналога в UDP-пакете сохраняются значения по умолчанию.

## Локальная сборка и проверка

Сборка использует ARM64-образ организаторов с ROS 2 Humble на Ubuntu 22.04. Применимость образа на физическом Jetson с L4T R32.5 требует проверки. [Базовый образ организаторов](https://github.com/cyberbanana777/ros2-base-docker-images/tree/main/ros2-base-humble-arm64)

Из корня репозитория выполните:

```bash
docker buildx build --platform linux/arm64 --load -f Dockerfile.go1 \
  -t robohack:go1-telemetry .

docker run --rm --platform linux/arm64 --network none \
  -e ROS_LOCALHOST_ONLY=1 \
  --mount "type=bind,src=$PWD/src/go1_hardware/test/loopback.py,dst=/tmp/loopback.py,readonly" \
  robohack:go1-telemetry python3 /tmp/loopback.py
```

Тест подаёт синтетические UDP-кадры, принимает реальные ROS-сообщения с полями суставов и IMU и проверяет, что на сокет контроллера ничего не отправлено. В тесте используются loopback и временные порты.

## Проверка ядра T3 на C++

Библиотека `go1_t3_policy` вычисляет цели суставов из состояния, команды скорости и шага времени. Тест сравнивает углы, скорости, моменты и коэффициенты с реализацией T3 на Python, используя тот же чекпойнт. Для теста нужен Python с NumPy.

```bash
build_dir=$(mktemp -d /tmp/go1-t3-cpp.XXXXXX)
cmake -S src/go1_locomotion/cpp -B "$build_dir" -DPython3_EXECUTABLE="$(command -v python3)"
cmake --build "$build_dir"
ctest --test-dir "$build_dir" --output-on-failure
```

## Проверка T3 через ROS 2

Узел `go1_t3_preview` принимает `/lowstate` и `/go1_t3_preview/cmd_vel` (`geometry_msgs/msg/TwistStamped`). Время в `header.stamp` — время создания команды по системным часам. Расчётные углы, скорости и моменты публикуются как `sensor_msgs/msg/JointState` в `/go1_t3_preview/targets`. Топик `/go1_t3_preview/status` показывает, готов ли расчёт или какого входа он ждёт.

По умолчанию команда действует 250 мс с момента создания, а кадр `/lowstate` — 100 мс с момента приёма в ROS 2. Повторные и более старые `tick` игнорируются. При пропадании телеметрии расчёт останавливается и команда сбрасывается. После восстановления нужен новый `TwistStamped`, созданный уже после первого пригодного кадра. Узел публикует только диагностические цели и статус.

После сборки ARM64-образа запустите тест с синтетическими сообщениями:

```bash
docker run --rm --platform linux/arm64 --network none \
  -e ROS_LOCALHOST_ONLY=1 \
  --mount "type=bind,src=$PWD/src/go1_hardware/test/preview.py,dst=/tmp/preview.py,readonly" \
  robohack:go1-telemetry python3 /tmp/preview.py
```

## Дальнейшая интеграция

1. Сверить с организаторами адрес на внутреннем Ethernet, адрес и UDP-порт контроллера, `ROS_DOMAIN_ID` и доступ к контейнерам. Для приёмника нужен явный параметр `local_ip`. Значения `local_port=8090`, `peer_ip=192.168.123.10` и `peer_port=8007` взяты из FreeDog. Запуск пассивного узла сам по себе не инициирует поток телеметрии. [Документация FreeDog](https://github.com/Urika000/free-dog-unitree-safety/blob/main/README.md)
2. Для очного режима T3 согласовать часы источника команд и Jetson, способ формирования `TwistStamped` и контроль возраста суставных команд перед отправкой. При одновременной нагрузке на Jetson измерить CPU, память и задержки цикла.
3. До подготовки драйвера команд согласовать с организаторами использование защищённого транспорта FreeDog, проверку самоколлизий и процедуру остановки при потере связи. Стартовый пакет FreeDog способен изменить режим приводов и требует того же разрешения, что и движение. Проверка политики проводится на кране с согласованием организаторов и явным разрешением пользователя. [Правила репозитория](../AGENTS.md)
