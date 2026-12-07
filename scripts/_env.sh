#!/usr/bin/env bash
# Общее окружение для скриптов запуска.
# shellcheck shell=bash

CLOVER2_WS="${CLOVER2_WS:-$HOME/clover2-dev}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"

if [ -f "$ROS_SETUP" ]; then
  # shellcheck disable=SC1090
  source "$ROS_SETUP"
fi

if [ -f "$CLOVER2_WS/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "$CLOVER2_WS/install/setup.bash"
else
  echo "Не найден $CLOVER2_WS/install/setup.bash — сначала соберите workspace." >&2
  exit 1
fi
