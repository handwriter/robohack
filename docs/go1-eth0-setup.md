# Восстановление eth0 на Go1 после перезагрузки

Команды выполняет администратор на головном Jetson `dog_hat` (`unitree_go1_S_N_hat`). У `team1` есть права проверить адрес и маршрут. На проверенном роботе внутренний адрес Jetson — `192.168.123.16/24`, адрес контроллера — `192.168.123.10`.

Проверьте адрес на `eth0`:

```bash
ip -br -4 addr show dev eth0
```

Если адреса нет, создайте временный профиль NetworkManager. Если профиль `go1-internal` уже существует, выполните только последнюю команду в блоке.

```bash
sudo nmcli connection add type ethernet ifname eth0 \
  con-name go1-internal autoconnect no save no \
  -- ipv4.method manual ipv4.addresses 192.168.123.16/24 \
  ipv4.never-default yes ipv6.never-default yes

sudo nmcli connection up id go1-internal ifname eth0
```

Проверьте адрес, маршрут и связь с контроллером:

```bash
ip -br -4 addr show dev eth0
ip -4 route get 192.168.123.10
ping -n -c 2 -W 1 -I eth0 192.168.123.10
```

В маршруте ожидается `dev eth0 src 192.168.123.16`. Маршрут по умолчанию остаётся через Wi‑Fi. Профиль хранится в памяти до перезапуска NetworkManager или Jetson.
