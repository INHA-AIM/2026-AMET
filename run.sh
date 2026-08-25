#!/usr/bin/env bash

_amet_run() (
  set -euo pipefail

  local script_root repository_root workspace_root
  script_root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
  if [[ -f "${script_root}/config/system.yaml" ]]; then
    repository_root="${script_root}"
    workspace_root="${script_root}"
  elif [[ -f "${script_root}/2026-AMET/config/system.yaml" ]]; then
    repository_root="${script_root}/2026-AMET"
    workspace_root="${script_root}"
  else
    echo "Cannot locate 2026-AMET repository from ${script_root}" >&2
    return 1
  fi
  local system_config="${repository_root}/config/system.yaml"
  local profile="${AMET_PROFILE:-vehicle}"
  local enable_motion="${AMET_ENABLE_MOTION:-true}"
  local enable_detector="${AMET_ENABLE_DETECTOR:-true}"
  local -a amet_child_pids=()

  _amet_cleanup() {
    local child_pid
    trap - EXIT INT TERM
    for child_pid in "${amet_child_pids[@]}"; do
      kill -TERM "${child_pid}" 2>/dev/null || true
    done
    for child_pid in "${amet_child_pids[@]}"; do
      wait "${child_pid}" 2>/dev/null || true
    done
  }
  trap _amet_cleanup EXIT INT TERM

  if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    echo "ROS 2 Jazzy setup not found: /opt/ros/jazzy/setup.bash" >&2
    return 1
  fi
  if [[ ! -f "${system_config}" ]]; then
    echo "AMET system configuration not found: ${system_config}" >&2
    return 1
  fi

  set +u
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  set -u

  cd "${workspace_root}"
  if ! command -v colcon >/dev/null 2>&1; then
    echo "colcon not found after sourcing ROS 2 Jazzy" >&2
    return 1
  fi

  echo "Building AMET runtime packages"
  colcon build --symlink-install --packages-up-to amet_bringup

  if [[ ! -f "${workspace_root}/install/setup.bash" ]]; then
    echo "AMET workspace setup not found after build: ${workspace_root}/install/setup.bash" >&2
    return 1
  fi
  set +u
  # shellcheck disable=SC1091
  source "${workspace_root}/install/setup.bash"
  set -u

  echo "Starting AMET competition pipeline: semantic road path + lidar + planning/control"
  echo "Profile: ${profile}"
  echo "Motion control: ${enable_motion}"
  echo "Camera detector: ${enable_detector}"
  echo "Road Sem viewer: configured by config/system.yaml"

  export OMP_WAIT_POLICY=passive
  ros2 launch amet_bringup amet.launch.py \
    profile:="${profile}" \
    road_source:=sem \
    enable_motion:="${enable_motion}" \
    enable_detector:="${enable_detector}"
)

_amet_run "$@"
unset -f _amet_run
