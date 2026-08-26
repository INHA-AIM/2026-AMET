#!/usr/bin/env bash

# 2026 AMET 대회용 단일 진입점.
# 운영진이 OT 자료에 명시된 아래 명령을 출발 직전 한 번 실행한다.
#
#   source /home/physicar/physicar_ws/run.sh
#
# 따라서 인자나 인터넷 연결 없이 차량용 인지, 신호등, LiDAR, 판단·제어를 모두
# 시작해야 한다. 대회 전 colcon 빌드와 모델 배치는 끝나 있어야 하며, 이 파일은
# source 되어도 운영진의 셸을 exit 하지 않는다.

_amet_run() (
  set -euo pipefail

  local workspace_root
  workspace_root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
  # 환경변수는 개발/모의주행 때만 쓰는 override다. 공식 명령은 아무 변수도
  # 주지 않으므로 아래 대회 기본값(vehicle, 실제 주행, 신호등 사용)이 적용된다.
  local profile="${AMET_PROFILE:-vehicle}"
  local enable_motion="${AMET_ENABLE_MOTION:-true}"
  local start_detector="${AMET_START_DETECTOR:-true}"
  # 신호등을 몇 초 기다릴지. -1=인지 토픽에서 초록이 올 때까지 무한정 기다렸다가
  # 오는 즉시 출발(기본, 시간으로 자동 출발하지 않는다). 0=즉시 출발. 그 밖의
  # 양수=그 초 뒤 자동 출발(시험용).
  local start_timeout_sec="${AMET_START_TIMEOUT_SEC:--1.0}"
  local detector_model_path="${DETECTOR_MODEL_PATH:-${MODEL_PATH:-${workspace_root}/models/object_detection/v15_refined/best_ncnn_model}}"
  local road_model_path="${ROAD_MODEL_PATH:-${workspace_root}/models/road_segmentation/real_mix_v1/best_ncnn_model}"
  local ros_domain_id="${ROS_DOMAIN_ID:-0}"
  local simulator_wait_sec="${SIMULATOR_WAIT_SEC:-5}"
  local detector_wait_sec="${DETECTOR_WAIT_SEC:-2}"
  local cleanup_started=false
  local -a child_pids=()

  # Invoked indirectly by the EXIT/INT/TERM trap.
  # shellcheck disable=SC2317
  cleanup() {
    trap - EXIT INT TERM
    if [[ "${cleanup_started:-false}" == true ]]; then
      return
    fi
    cleanup_started=true

    if ((${#child_pids[@]} == 0)); then
      return
    fi

    echo
    echo "Stopping AMET pipeline..."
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
  local -a stale_pids=()
  mapfile -t stale_pids < <(pgrep -f "amet_perception/(bev_node|road_sem_node|detector_node|traffic_light_roi_node|camera_pose_hold)|amet_lidar_perception/lidar_obstacle_node|amet_planning_control/control_node" 2>/dev/null || true)
  if ((${#stale_pids[@]} > 0)); then
    if [[ "${FORCE_RESTART:-0}" == "1" ]]; then
      echo "[0/3] AMET stack already running (${stale_pids[*]}); FORCE_RESTART=1 -> terminating it first."
      kill -TERM "${stale_pids[@]}" 2>/dev/null || true
      sleep 3
      kill -KILL "${stale_pids[@]}" 2>/dev/null || true
      sleep 1
    else
      echo "AMET nodes are already running (pids: ${stale_pids[*]})." >&2
      echo "Running a second stack breaks it: bev_node cannot bind port 5000 and dies," >&2
      echo "so control_node never receives a lane and the vehicle stays stopped." >&2
      echo >&2
      echo "Stop the other run (Ctrl+C in its terminal), or restart automatically:" >&2
      echo "  FORCE_RESTART=1 ./run.sh" >&2
      return 1
    fi
  fi

  if [[ "${profile}" != "vehicle" && "${profile}" != "sim" ]]; then
    echo "AMET_PROFILE must be vehicle or sim, got: ${profile}" >&2
    return 1
  fi
  if [[ "${enable_motion}" != "true" && "${enable_motion}" != "false" ]]; then
    echo "AMET_ENABLE_MOTION must be true or false, got: ${enable_motion}" >&2
    return 1
  fi
  if [[ "${start_detector}" != "true" && "${start_detector}" != "false" ]]; then
    echo "AMET_START_DETECTOR must be true or false, got: ${start_detector}" >&2
    return 1
  fi
  if ! [[ "${start_timeout_sec}" =~ ^-?[0-9]+([.][0-9]+)?$ ]]; then
    echo "AMET_START_TIMEOUT_SEC must be a number, got: ${start_timeout_sec}" >&2
    return 1
  fi
  if [[ "${start_detector}" == "true" && "${profile}" == "sim" && ! -d "${detector_model_path}" ]]; then
    echo "Detector NCNN model directory not found: ${detector_model_path}" >&2
    return 1
  fi
  if [[ ! -d "${road_model_path}" ]]; then
    echo "Road-semantic NCNN model directory not found: ${road_model_path}" >&2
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
  # Native vehicle images keep ML wheels in this system-site-packages venv.
  # ROS console scripts are generated with /usr/bin/python3, so expose the
  # venv's packages explicitly instead of relying on PATH/shebang selection.
  if [[ -d /opt/amet-ml/lib/python3.12/site-packages ]]; then
    export PYTHONPATH="/opt/amet-ml/lib/python3.12/site-packages:${PYTHONPATH:-}"
  fi
  if ! python3 -c 'import ncnn, ultralytics' >/dev/null 2>&1; then
    echo "Missing semantic runtime: ultralytics and ncnn are required." >&2
    echo "Use the ML image or install docker/requirements-ml.txt." >&2
    return 1
  fi

  if [[ "${profile}" == "sim" ]]; then
    if ! ros2 pkg prefix physicar_bringup >/dev/null 2>&1 \
       && ! pgrep -f "physicar_bringup sim.launch.py" >/dev/null 2>&1; then
      echo "ROS package not found: physicar_bringup" >&2
      echo "Make sure the simulator package is installed and its setup.bash is sourced." >&2
      return 1
    fi

    if pgrep -f "physicar_bringup sim.launch.py" >/dev/null 2>&1 \
       || pgrep -x "gz" >/dev/null 2>&1 || pgrep -f "^gz sim" >/dev/null 2>&1; then
      echo "[1/3] Simulator already running; skipping launch."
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
  else
    echo "[1/3] Vehicle profile selected; using real camera, LiDAR, and odometry topics."
  fi

  if [[ "${start_detector}" == "true" ]]; then
    if [[ "${profile}" == "vehicle" ]]; then
      echo "[2/3] Starting race ROI+HSV traffic-light detector..."
      ros2 launch amet_bringup traffic_light_roi.launch.py \
        green_flag_topic:=/traffic_light/green_flag \
        publish_debug:=true &
    else
      echo "[2/3] Starting model traffic-light detector for simulation..."
      ros2 launch amet_bringup detector.launch.py \
        profile:="${profile}" \
        model_path:="${detector_model_path}" \
        debug_image:=false &
    fi
    child_pids+=("$!")

    sleep "${detector_wait_sec}"
    if ! kill -0 "${child_pids[-1]}" 2>/dev/null; then
      echo "Traffic-light detector exited before initialization completed." >&2
      return 1
    fi
  else
    echo "[2/3] Traffic-light detector disabled."
  fi

  echo "[3/3] Starting AMET perception, planning, and control..."
  ros2 launch amet_bringup amet.launch.py \
    profile:="${profile}" \
    road_model_path:="${road_model_path}" \
    enable_motion:="${enable_motion}" \
    start_timeout_sec:="${start_timeout_sec}" &
  local pipeline_pid="$!"
  child_pids+=("${pipeline_pid}")

  echo
  echo "All processes started: profile=${profile}, motion=${enable_motion}, start_timeout_sec=${start_timeout_sec}, ROS_DOMAIN_ID=${ROS_DOMAIN_ID}."
  if [[ "${start_timeout_sec}" == "-1" || "${start_timeout_sec}" == "-1.0" ]]; then
    echo "The vehicle will wait until confirmed GREEN is published."
  elif [[ "${start_timeout_sec}" == "0" || "${start_timeout_sec}" == "0.0" ]]; then
    echo "WARNING: GREEN start gate is bypassed; motion may begin as soon as sensor inputs are valid."
  else
    echo "The vehicle waits for confirmed GREEN, or starts automatically after ${start_timeout_sec}s."
  fi
  echo "Press Ctrl+C once to stop the complete pipeline."

  # The race HSV detector intentionally exits after broadcasting GREEN for
  # five seconds.  That is normal and must not tear down the driving stack.
  wait "${pipeline_pid}" || true
  echo "The AMET driving launch exited; stopping the remaining processes." >&2
)

_amet_run "$@"
_amet_status=$?
unset -f _amet_run

# OT의 공식 명령은 source다. 여기서 exit 하면 실행 실패나 Ctrl+C 뒤 운영진이
# 쓰는 셸까지 닫히므로 source일 때는 return하고, ./run.sh일 때만 exit한다.
if [[ "${BASH_SOURCE[0]}" != "$0" ]]; then
  return "${_amet_status}"
fi
exit "${_amet_status}"
