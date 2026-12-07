#!/usr/bin/env bash
# Ручной запуск ROS-ноды миссии (веб-интерфейс делает это кнопкой «Старт»).
set -eo pipefail

source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/_env.sh"

PARAMS="$(ros2 pkg prefix leap_inspector)/share/leap_inspector/config/leap.yaml"

exec ros2 run leap_inspector mission --ros-args --params-file "$PARAMS" "$@"
