#!/usr/bin/env bash
# Настройка проекта: проверка окружения, сборка пакетов, генерация мира.
set -eo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CLOVER2_WS="${CLOVER2_WS:-$HOME/clover2-dev}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
SEED="${SEED:-}"

echo "== Обследование ЛЭП: настройка =="
echo "репозиторий: $REPO_DIR"
echo "workspace:   $CLOVER2_WS"

if [ ! -f "$ROS_SETUP" ]; then
  echo "Не найден $ROS_SETUP. Укажите ROS_SETUP или установите ROS 2 Jazzy." >&2
  exit 1
fi
# shellcheck disable=SC1090
source "$ROS_SETUP"

if [ ! -d "$CLOVER2_WS" ]; then
  echo "Не найден workspace Клевера: $CLOVER2_WS" >&2
  echo "Склонируйте clover2-dev или задайте CLOVER2_WS." >&2
  exit 1
fi

case "$REPO_DIR" in
  "$CLOVER2_WS"/src/*) ;;
  *)
    echo "Репозиторий должен находиться внутри $CLOVER2_WS/src." >&2
    echo "Скопируйте папку leap-inspector туда и запустите скрипт снова." >&2
    exit 1
    ;;
esac

if [ ! -f "$CLOVER2_WS/install/setup.bash" ]; then
  echo "Workspace ещё не собран. Сначала выполните:" >&2
  echo "  cd $CLOVER2_WS && colcon build --symlink-install" >&2
  exit 1
fi
# shellcheck disable=SC1091
source "$CLOVER2_WS/install/setup.bash"

echo "[1/3] Проверка Python-зависимостей"
python3 - <<'PY'
import sys

try:
    import cv2
    import numpy  # noqa: F401
except ImportError as exc:
    raise SystemExit(
        "Не найдены cv2/numpy. Установите: sudo apt install python3-opencv python3-numpy"
    ) from exc

print("OpenCV:", cv2.__version__)
if not hasattr(cv2, "aruco"):
    raise SystemExit(
        "В OpenCV нет модуля aruco. Нужен пакет с contrib: "
        "sudo apt install python3-opencv (или opencv-contrib-python)"
    )
PY

echo "[2/3] Сборка leap_interfaces и leap_inspector"
cd "$CLOVER2_WS"
colcon build --symlink-install --packages-select leap_interfaces leap_inspector
# shellcheck disable=SC1091
source install/setup.bash

echo "[3/3] Генерация мира, карты ArUco и эталона"
if [ -n "$SEED" ]; then
  echo "seed: $SEED"
  ros2 run leap_inspector generate_world --seed "$SEED"
else
  echo "seed не задан — будет сгенерирован новый случайный мир"
  ros2 run leap_inspector generate_world
fi

cat <<EOF

Готово. Seed напечатан выше — сохраните его, чтобы повторить этот мир.

Дальнейшие шаги:
  1) ./scripts/run_sim.sh          — запустить Gazebo с макетом ЛЭП
  2) ./scripts/run_web.sh          — запустить веб-интерфейс (http://localhost:8000)
  3) нажать «Старт» в браузере

Перегенерация мира:
  ./scripts/generate_world.sh               # новый случайный мир
  ./scripts/generate_world.sh --seed 123    # воспроизводимый мир
  SEED=123 ./scripts/setup.sh               # пересборка + мир с seed 123
EOF
