#!/usr/bin/env bash
# Генерация нового случайного мира, карты ArUco и эталона.
set -eo pipefail

source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/_env.sh"

exec ros2 run leap_inspector generate_world "$@"
