#!/usr/bin/env bash
# Запуск Gazebo с макетом ЛЭП, расширенной картой ArUco и двумя камерами.
set -eo pipefail

source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/_env.sh"

exec ros2 launch leap_inspector sim.launch.py "$@"
