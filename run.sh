#!/usr/bin/env bash

_amet_run() (
  set -euo pipefail

  local workspace_root
  workspace_root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
  local model_path="${MODEL_PATH:-${workspace_root}/models/object_detection/v15_refined/best_ncnn_model}"
  local ros_domain_id="${ROS_DOMAIN_ID:-0}"
  local simulator_wait_sec="${SIMULATOR_WAIT_SEC:-5}"
  local detector_wait_sec="${DETECTOR_WAIT_SEC:-2}"
  local cleanup_started=false
  local -a child_pids=()

  # Invoked indirectly by the EXIT/INT/TERM trap.
  # shellcheck disable=SC2317
  cleanup() {
    if [[ "${cleanup_started}" == true ]]; then
      return
    fi
    cleanup_started=true

    if ((${#child_pids[@]} == 0)); then
      return
    fi

    echo
    echo "Stopping simulator, detector, and AMET nodes..."
    for pid in "${child_pids[@]}"; do
      if kill -0 "${pid}" 2>/dev/null; then
        kill -INT "${pid}" 2>/dev/null || true
      fi
    done
    wait "${child_pids[@]}" 2>/dev/null || true
  }

  trap cleanup EXIT INT TERM

  if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    echo "ROS 2 Jazzy setup not found: /opt/ros/jazzy/setup.bash" >&2
    return 1
  fi
  if [[ ! -f "${workspace_root}/install/setup.bash" ]]; then
    echo "AMET workspace setup not found: ${workspace_root}/install/setup.bash" >&2
    echo "Build the workspace before running this script." >&2
    return 1
  fi
  if [[ ! -d "${model_path}" ]]; then
    echo "NCNN model directory not found: ${model_path}" >&2
    echo "Set it explicitly, for example:" >&2
    echo "  MODEL_PATH=${workspace_root}/models/object_detection/v12_refined/best_ncnn_model ./run.sh" >&2
    return 1
  fi

  set +u
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  # shellcheck disable=SC1091
  source "${workspace_root}/install/setup.bash"
  if [[ -f /opt/physicar/install/setup.bash ]]; then
    # shellcheck disable=SC1091
    source /opt/physicar/install/setup.bash
  fi
  set -u

  export ROS_DOMAIN_ID="${ros_domain_id}"

  if ! ros2 pkg prefix physicar_bringup >/dev/null 2>&1 \
     && ! pgrep -f "physicar_bringup sim.launch.py" >/dev/null 2>&1; then
    echo "ROS package not found: physicar_bringup" >&2
    echo "Make sure the simulator package is installed and its setup.bash is sourced." >&2
    return 1
  fi

  if pgrep -f "physicar_bringup sim.launch.py" >/dev/null 2>&1 \
     || pgrep -x "gz" >/dev/null 2>&1 || pgrep -f "^gz sim" >/dev/null 2>&1; then
    echo "[1/3] Simulator already running (started outside this script); skipping launch."
  else
    echo "[1/3] Starting simulator and ROS-GZ bridge..."
    ros2 launch physicar_bringup sim.launch.py &
    child_pids+=("$!")

    sleep "${simulator_wait_sec}"
    if ! kill -0 "${child_pids[-1]}" 2>/dev/null; then
      echo "Simulator launch exited before initialization completed." >&2
      return 1
    fi
  fi

  echo "[2/3] Starting traffic-light detector..."
  ros2 launch amet_bringup detector.launch.py \
    profile:=sim \
    model_path:="${model_path}" &
  child_pids+=("$!")

  sleep "${detector_wait_sec}"
  if ! kill -0 "${child_pids[-1]}" 2>/dev/null; then
    echo "Traffic-light detector exited before initialization completed." >&2
    return 1
  fi

  echo "[3/3] Starting AMET perception, planning, and control..."
  ros2 launch amet_bringup amet.launch.py \
    profile:=sim \
    enable_motion:=true &
  child_pids+=("$!")

  echo
  echo "All processes started with ROS_DOMAIN_ID=${ROS_DOMAIN_ID}."
  echo "The vehicle will wait until confirmed GREEN is published."
  echo "Press Ctrl+C once to stop the complete pipeline."

  wait -n "${child_pids[@]}" || true
  echo "A launch process exited; stopping the remaining processes." >&2
)

_amet_run "$@"
unset -f _amet_run
