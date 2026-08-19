#!/usr/bin/env bash

_amet_run() (
  set -euo pipefail

  local profile="${AMET_PROFILE:-sim}"
  local enable_motion="${AMET_ENABLE_MOTION:-false}"
  local workspace_root="${AMET_WORKSPACE:-/home/physicar/physicar_ws}"

  case "${profile}" in
    mock|sim|vehicle) ;;
    *)
      echo "Unsupported AMET_PROFILE: ${profile}" >&2
      return 2
      ;;
  esac

  if [[ -f /opt/ros/jazzy/setup.bash ]]; then
    set +u
    # shellcheck disable=SC1091
    source /opt/ros/jazzy/setup.bash
    set -u
  fi

  if [[ -f "${workspace_root}/install/setup.bash" ]]; then
    set +u
    # shellcheck disable=SC1091
    source "${workspace_root}/install/setup.bash"
    set -u
  elif [[ -f install/setup.bash ]]; then
    set +u
    # shellcheck disable=SC1091
    source install/setup.bash
    set -u
  else
    echo "AMET workspace is not built. Run colcon build first." >&2
    return 1
  fi

  ros2 launch amet_bringup amet.launch.py \
    profile:="${profile}" enable_motion:="${enable_motion}"
)

_amet_run "$@"
unset -f _amet_run
