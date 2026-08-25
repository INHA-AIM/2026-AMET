#!/usr/bin/env bash

_amet_run() (
  set -euo pipefail

  local workspace_root
  local repository_root
  if [[ -n "${AMET_WORKSPACE_ROOT:-}" ]]; then
    workspace_root="${AMET_WORKSPACE_ROOT}"
  elif [[ -f /home/physicar/physicar_ws/install/setup.bash ]]; then
    workspace_root="/home/physicar/physicar_ws"
  elif [[ -f /workspace/install/setup.bash ]]; then
    workspace_root="/workspace"
  else
    workspace_root="/home/physicar/physicar_ws"
  fi
  if [[ "${workspace_root}" == "/workspace" ]]; then
    repository_root="/workspace"
  else
    repository_root="${workspace_root}/2026-AMET"
  fi
  local profile="${AMET_PROFILE:-vehicle}"
  local enable_motion="${AMET_ENABLE_MOTION:-true}"
  local model_path="${AMET_MODEL_PATH:-${repository_root}/models/object_detection/v15_refined/best_ncnn_model}"
  local detector_debug="${AMET_DETECTOR_DEBUG:-false}"
  local ncnn_threads="${AMET_NCNN_THREADS:-2}"

  if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    echo "ROS 2 Jazzy setup not found: /opt/ros/jazzy/setup.bash" >&2
    return 1
  fi
  if [[ ! -f "${workspace_root}/install/setup.bash" ]]; then
    echo "AMET workspace setup not found: ${workspace_root}/install/setup.bash" >&2
    return 1
  fi
  if [[ ! -f "${model_path}/model.ncnn.param" || ! -f "${model_path}/model.ncnn.bin" ]]; then
    echo "AMET object detector model not found: ${model_path}" >&2
    return 1
  fi
  if [[ "${profile}" != "vehicle" && "${profile}" != "sim" && "${profile}" != "mock" ]]; then
    echo "Invalid AMET_PROFILE: ${profile}" >&2
    return 1
  fi
  if [[ "${enable_motion}" != "true" && "${enable_motion}" != "false" ]]; then
    echo "AMET_ENABLE_MOTION must be true or false: ${enable_motion}" >&2
    return 1
  fi

  set +u
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  # shellcheck disable=SC1091
  source "${workspace_root}/install/setup.bash"
  set -u

  echo "Starting AMET competition pipeline"
  echo "  profile: ${profile}"
  echo "  object detector: ${model_path}"
  echo "  motion control: ${enable_motion}"

  ros2 launch amet_bringup detector.launch.py \
    profile:="${profile}" \
    model_path:="${model_path}" \
    debug_image:="${detector_debug}" \
    ncnn_threads:="${ncnn_threads}" &
  local detector_pid=$!

  ros2 launch amet_bringup amet.launch.py \
    profile:="${profile}" \
    enable_motion:="${enable_motion}" &
  local pipeline_pid=$!

  _cleanup_amet() {
    trap - EXIT INT TERM
    kill -INT "${detector_pid}" "${pipeline_pid}" 2>/dev/null || true
    wait "${detector_pid}" "${pipeline_pid}" 2>/dev/null || true
  }
  trap _cleanup_amet EXIT INT TERM

  set +e
  wait -n "${detector_pid}" "${pipeline_pid}"
  local status=$?
  set -e
  _cleanup_amet
  return "${status}"
)

_amet_run "$@"
unset -f _amet_run
