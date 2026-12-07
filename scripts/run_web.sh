#!/usr/bin/env bash
# Веб-интерфейс оператора: http://localhost:8000
set -eo pipefail

source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/_env.sh"

exec ros2 run leap_inspector web --port "${WEB_PORT:-8000}"
