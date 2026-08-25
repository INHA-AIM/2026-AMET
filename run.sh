#!/usr/bin/env bash

_amet_run() (
  set -euo pipefail

  local repository_root
  repository_root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
  local workspace_root="${repository_root}"
  local system_config="${repository_root}/config/system.yaml"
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

  cd "${repository_root}"
  if ! command -v colcon >/dev/null 2>&1; then
    echo "colcon not found after sourcing ROS 2 Jazzy" >&2
    return 1
  fi

  echo "Building AMET runtime packages"
  colcon build --symlink-install --packages-up-to \
    amet_perception amet_lidar_perception amet_planning_control

  if [[ ! -f "${workspace_root}/install/setup.bash" ]]; then
    echo "AMET workspace setup not found after build: ${workspace_root}/install/setup.bash" >&2
    return 1
  fi
  set +u
  # shellcheck disable=SC1091
  source "${workspace_root}/install/setup.bash"
  set -u

  echo "Starting AMET competition pipeline: lidar + simulator pose + global-route control"
  echo "Motion control: ENABLED"

  ros2 run amet_perception bev_node \
    --ros-args --params-file "${system_config}" &
  amet_child_pids+=("$!")

  ros2 run amet_lidar_perception lidar_obstacle_node \
    --ros-args --params-file "${system_config}" &
  amet_child_pids+=("$!")

  ros2 run amet_perception sim_truth_publisher \
    --ros-args --params-file "${system_config}" &
  amet_child_pids+=("$!")

  ros2 run amet_planning_control control_node \
    --ros-args --params-file "${system_config}"
)

_amet_run "$@"
unset -f _amet_run
