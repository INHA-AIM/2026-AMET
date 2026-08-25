#!/usr/bin/env bash

_amet_run() (
  set -euo pipefail

  local workspace_root="/home/physicar/physicar_ws"

  if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    echo "ROS 2 Jazzy setup not found: /opt/ros/jazzy/setup.bash" >&2
    return 1
  fi
  if [[ ! -f "${workspace_root}/install/setup.bash" ]]; then
    echo "AMET workspace setup not found: ${workspace_root}/install/setup.bash" >&2
    return 1
  fi

  set +u
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  # shellcheck disable=SC1091
  source "${workspace_root}/install/setup.bash"
  set -u

  echo "Starting AMET competition pipeline: camera BEV + lidar + planning/control"
  echo "Motion control: ENABLED"
  ros2 launch amet_bringup amet.launch.py profile:=vehicle enable_motion:=true
)

_amet_run "$@"
unset -f _amet_run
