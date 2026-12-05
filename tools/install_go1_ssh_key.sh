#!/usr/bin/env bash
# Добавляет публичный ключ ноутбука в authorized_keys пользователя на головном Jetson.
# Пароль вводится вручную в интерактивном запросе ssh.
set -euo pipefail

KEY="${1:-$HOME/.ssh/go1_team1.pub}"
TARGET="${2:-team1@10.10.3.200}"

if [ ! -f "$KEY" ]; then
    echo "Нет файла ключа: $KEY" >&2
    exit 1
fi

echo "Ключ $KEY будет добавлен на $TARGET. Введите пароль учётной записи, когда ssh попросит."
ssh -o PubkeyAuthentication=no -o PreferredAuthentications=password,keyboard-interactive "$TARGET" \
    'umask 077; mkdir -p ~/.ssh; touch ~/.ssh/authorized_keys; k=$(cat); grep -qxF "$k" ~/.ssh/authorized_keys || printf "%s\n" "$k" >> ~/.ssh/authorized_keys; echo "Ключ установлен"' \
    < "$KEY"
