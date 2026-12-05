# Запросы организаторам: команды с root

У учётной записи команды (`team1`) нет root. Ниже — команды, которые выполняет организатор со своим доступом на головном Jetson `dog_hat` (`10.10.3.200`). Для каждой указано, что она делает и зачем нужна. Плата общая с `team2`, эти настройки нужны обеим командам.

## 1. Постоянный адрес на внутреннем Ethernet

**Зачем.** Драйверы FreeDog обмениваются UDP-пакетами с контроллером Go1 (`192.168.123.10:8007`) и с Raspberry Pi штатной походки (`192.168.123.161:8082`) через `eth0`. В сети робота нет DHCP, поэтому `eth0` остаётся без адреса (`getting IP configuration`), и маршрут к `192.168.123.0/24` уходит в Wi‑Fi. Утренний временный профиль `go1-internal` пропал после перезагрузки около 12:42 5 декабря.

**Что делаем.** Переводим штатный профиль `Wired connection 1` на статический адрес `192.168.123.16/24` без шлюза. Маршрут по умолчанию и интернет остаются на Wi‑Fi `robot3`. Профиль сохраняется на диске и поднимается сам после перезагрузки. Адрес `.16` взят из FreeDog (`local_ip_eth`). Утром с ним контроллер отвечал на ping.

Проверить состояние до изменений:

```bash
nmcli -f NAME,UUID,DEVICE,STATE connection show
ip -br -4 addr show dev eth0
```

Изменить профиль:

```bash
sudo nmcli connection modify "Wired connection 1" \
  ipv4.method manual ipv4.addresses 192.168.123.16/24 ipv4.gateway "" \
  ipv4.never-default yes ipv6.method ignore connection.autoconnect yes
sudo nmcli connection up "Wired connection 1"
```

Проверить результат:

```bash
ip -br -4 addr show dev eth0                 # ожидается 192.168.123.16/24
ip -4 route get 192.168.123.10               # ожидается dev eth0 src 192.168.123.16
ip -4 route get 8.8.8.8                      # интернет по-прежнему через wlan0
ping -n -c 2 -W 1 -I eth0 192.168.123.10     # контроллер
ping -n -c 2 -W 1 -I eth0 192.168.123.161    # Raspberry Pi штатной походки
```

Откат к DHCP, если понадобится:

```bash
sudo nmcli connection modify "Wired connection 1" ipv4.method auto ipv4.addresses "" ipv4.never-default no
sudo nmcli connection up "Wired connection 1"
```

Если у организаторов принята другая схема адресов (например, отдельный адрес для каждой команды), подойдёт любой свободный адрес в `192.168.123.0/24`. Сообщите его нам: он передаётся драйверам параметром `local_ip`.

## 2. Без root, но нужно от организаторов

- Значение `ROS_DOMAIN_ID` для `team1`.
- Рабочий локальный registry `registry.lab.home.arpa` (сейчас `/v2/` отвечает `502`) и способ доверять его сертификату на Jetson. Пока пользуемся `registry.cookcloud.ru`.
- Порядок перевода Go1 Pro в низкоуровневый режим (выключение штатной походки) и время на кране с инструктором для первого запуска телеметрии.
