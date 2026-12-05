# Драйверы Go1 на C++: сборка, запуск, испытания

Пакет `go1_hardware` содержит два драйвера на основе форка FreeDog. Оба написаны на C++17 и без явного `enable_motion:=true` не отправляют роботу ни одного пакета. [Форк FreeDog](https://github.com/Urika000/free-dog-unitree-safety/blob/main/README.md) · [Релиз v0.1.0-beta.3](https://github.com/Urika000/free-dog-unitree-safety/releases/tag/v0.1.0-beta.3)

| Узел | Назначение | Куда шлёт |
| --- | --- | --- |
| `go1_highlevel_driver` | Штатная походка Unitree по `/cmd_vel` (задание № 2, ручное управление для карты) | `HighCmd` на `192.168.123.161:8082` |
| `go1_lowlevel_driver` | Низкоуровневые команды суставам с защитой Unitree (задание № 1, своя походка) | `LowCmd` на `192.168.123.10:8007` |
| `go1_telemetry` | Только приём LowState в `/lowstate`, ничего не отправляет | — |
| `go1_t3_preview` | Походка T3: `/cmd_vel` и `/lowstate` → цели суставов. С `publish_lowcmd:=true` — в `/lowcmd_bare` | — |
| `go1_task1_scenario` | Сценарий задания № 1 по времени → `/cmd_vel`, см. [go1-task1.md](go1-task1.md) | — |

**Одновременно запускать только один из двух драйверов.** Высокий и низкий уровень конфликтуют, а железо робота делится по времени с `team2`.

## Что внутри

Форматы пакетов перенесены из FreeDog в [freedog_wire.cpp](../src/go1_hardware/src/freedog_wire.cpp) и побайтно сверены с кодом форка: `HighCmd` (129 байт), `LowCmd` (614 байт с «шифрованным» CRC), `HighState` (1087 байт). Эталоны генерирует [freedog_wire_vectors.py](../src/go1_hardware/tools/freedog_wire_vectors.py) из исходников форка.

В `HighState` состояния моторов идут шагом 38 байт, как в структуре Unitree SDK 3.8. FreeDog читает их шагом 32 и помечает участок как неточный. Одометрия, скорость и режим (с 835 байта) совпадают в обоих вариантах. Углы суставов в `/joint_states` от штатной походки нужно сверить на первом живом кадре.

### Драйвер штатной походки

Логика в [highlevel_governor.cpp](../src/go1_hardware/src/highlevel_governor.cpp):

- без команд — режим 0 (штатная стойка);
- ненулевая `/cmd_vel` — режим 2 (ходьба рысью), скорость плавно разгоняется до команды;
- команда старше 0,3 с или нулевая — торможение внутри походки, 1 с ходьбы на месте, затем режим 1 (стойка);
- ограничения: вперёд 0,6 м/с, назад 0,3 м/с, вбок 0,2 м/с, поворот 0,6 рад/с, ускорения 1 м/с² и 2 рад/с².

Сервисы `std_srvs/Trigger`:

| Сервис | Что делает |
| --- | --- |
| `/go1_highlevel_driver/stop` | Остановка с фиксацией: `/cmd_vel` игнорируется до `resume` |
| `/go1_highlevel_driver/resume` | Снимает фиксацию, ждёт новую команду |
| `/go1_highlevel_driver/stand_down` | Лечь (режим 5). Только из стойки |
| `/go1_highlevel_driver/stand_up` | Встать (режим 6), затем стойка. Только лёжа |

Публикует `/odom` и TF `odom → base_link` (внутренняя одометрия Unitree), `/imu/data`, `/joint_states`, состояние — в `/go1_highlevel_driver/status`.

### Низкоуровневый драйвер

Повторяет правила `Go1Client.send_safe()` форка, логика в [lowlevel_session.cpp](../src/go1_hardware/src/lowlevel_session.cpp):

1. Принимает `/lowcmd_bare` (параметр `command_topic`; `unitree_go/msg/LowCmd`, первые 12 моторов, `mode=10`). Порядок `FR, FL, RR, RL`, в лапе `hip, thigh, calf`.
2. Отклоняет команду целиком при NaN, отрицательных коэффициентах, `Kp > 100` (у T3 `Kp` 87,4), `Kd > 4`, `|tau| > 15`.
3. Прижимает цели к оболочке суставов: hip ±0,6, thigh −0,6…2,6, calf −2,6…−0,9 рад. Это запас от сближения бедра с голенью и перекрещивания лап. Самоколлизии форк не проверяет, оболочка — наша мера.
4. Активный пакет отправляется только при свежем LowState (≤ 20 мс) с новым `tick` и свежей командой (≤ 50 мс).
5. Вызывает штатные `Safety::PositionLimit` и `Safety::PowerProtect(…, 9)` из Unitree SDK `4539a6c`. Это те же функции, что форк вызывает через `robot_interface`.
6. При срабатывании `PowerProtect` один раз отправляет кадр с `mode=0` и блокирует сеанс. Снять блокировку можно только перезапуском драйвера.
7. Пока нет нового `tick`, последний проверенный пакет повторяется не больше 3 раз, дальше отправка прекращается.

Параметры — в [lowlevel_driver.yaml](../src/go1_hardware/config/lowlevel_driver.yaml). Флаги запуска:

| Флаг | По умолчанию | Смысл |
| --- | --- | --- |
| `enable_motion` | `false` | Без него драйвер только слушает порт 8090 |
| `idle_frames` | `false` | Без команды слать стартовый кадр FreeDog (`mode=0`, нулевые коэффициенты). Держит поток телеметрии, моторы без момента |
| `allow_startup_packet` | `false` | Разрешает сервис `~/request_telemetry` — один стартовый кадр |

## Сборка

Рабочий вариант на головном Jetson — в образе `dustynv/ros:humble-pytorch-l4t-r32.7.1`, который уже есть на плате:

```bash
bash tools/jetson_dusty_build.sh    # результат в ~/robohack-ws, лог ~/robohack-logs/dusty-build.log
bash tools/go1_run.sh tests
```

В этом образе нет `rosidl_generator_dds_idl`, поэтому из `unitree_go` убирается только генерация IDL для Connext. На ROS 2 это не влияет. gcc 7.5 в образе не выводит сигнатуру лямбды-обработчика сервиса внутри шаблона, поэтому обработчики передаются как `std::function`.

Вариант на базовом образе организаторов — `bash tools/jetson_build.sh` ([Dockerfile.go1](../Dockerfile.go1)). Он ждёт, пока образ `ros2-base-humble-arm64` докачается. На медленном интернете робота за смену этого не произошло.

Тесты логики без ROS можно собрать на любой машине с g++ 9+:

```bash
cd src/go1_hardware
g++ -std=c++17 -I src -I test src/freedog_wire.cpp test/freedog_wire_test.cpp -o /tmp/wire && /tmp/wire
g++ -std=c++17 -I src src/freedog_wire.cpp src/highlevel_governor.cpp test/highlevel_governor_test.cpp -o /tmp/gov && /tmp/gov
g++ -std=c++17 -I src src/freedog_wire.cpp src/lowlevel_session.cpp test/lowlevel_session_test.cpp -o /tmp/ses && /tmp/ses
```

## Запуск на Jetson

Нужен адрес на `eth0` (см. [запросы организаторам](go1-admin-requests.md)). Узлы запускает [tools/go1_run.sh](../tools/go1_run.sh), каждый в своём контейнере с сетью хоста:

```bash
bash tools/go1_run.sh high          # штатная походка, пробный режим
bash tools/go1_run.sh low           # низкий уровень, только слушает
```

Пробный режим (без `enable_motion`) безопасен: проверяет граф ROS и показывает в `status`, что ушло бы роботу.

```bash
bash tools/go1_run.sh ros2 topic echo /go1_highlevel_driver/status
bash tools/go1_run.sh ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
```

## Порядок испытаний (выполняют участники с инструктором)

Любой запуск с `enable_motion:=true` — физическое испытание. Нужны разрешение участника, согласование с организаторами и свободный от `team2` робот.

### Штатная походка

1. Робот стоит на полу в штатном режиме, вокруг свободно, у инструктора пульт.
2. Запустить драйвер с `enable_motion:=true`, проверить в `status` свежий HighState и заряд батареи.
3. Короткие команды `/cmd_vel` 0,2 м/с. По заметке FreeDog команда 0,1 м/с в их испытании походку не запускала.
4. Остановка: перестать публиковать `/cmd_vel` (через 0,3 с торможение) или вызвать `stop`.

### Низкий уровень (телеметрия и своя походка) — только на кране

Перевод Go1 Pro в режим разработчика с пульта, по данным организаторов:

1. **L2+A** — робот приседает.
2. **L2+A** — робот ложится.
3. **L2+B** — демпфирование, моторы без момента.
4. **L1+L2+Start** — выключение штатной походки, переход к низкоуровневому управлению.

Затем:

1. Робот надёжно висит на кране, лапы свободны, независимая аварийная остановка у инструктора.
2. Запустить `bash tools/go1_run.sh low enable_motion:=true idle_frames:=true`. Драйвер шлёт стартовые кадры `mode=0`. В `/go1_lowlevel_driver/status` должны расти `states`, а в `/lowstate` — появиться данные.
3. Проверить в покое: частоту, `tick`, кватернион IMU, углы 12 суставов и их знаки. Записать в [журнал](go1-onsite-log.md).
4. Только после этого — T3 на кране, отдельным разрешением:

```bash
# В отдельных терминалах на Jetson
bash tools/go1_run.sh low enable_motion:=true idle_frames:=true
bash tools/go1_run.sh t3 -p publish_lowcmd:=true -p engage_time:=3.0
bash tools/go1_run.sh ros2 topic pub -r 50 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0}}"
```

`go1_t3_preview` с `publish_lowcmd:=true` отправляет цели T3 в `/lowcmd_bare`, драйвер принимает их оттуда. Сценарий задания № 1 вместо ручной команды — в [go1-task1.md](go1-task1.md). После каждого запуска расчёта `Kp` и момент нарастают от нуля за `engage_time`, `Kd` действует сразу. Команда скорости — `/cmd_vel` (`Twist`, действует 250 мс от приёма) или `~/cmd_vel` (`TwistStamped`, 250 мс от времени создания по системным часам). Если поток команд прекращается, T3 перестаёт публиковать, а драйвер через 50 мс прекращает активные пакеты. Отклонённые драйвером команды видны в `/go1_lowlevel_driver/status`. Значения T3: `Kp` 87,4, `Kd` 2,08.

Поведение контроллера при прекращении потока команд и реакция на кадр `mode=0` после срабатывания защиты на железе не проверялись. По README форка удержание позиции пропадало после остановки отправки.
