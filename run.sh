#!/usr/bin/env bash
# AMET 진입 스크립트.
#
# 대회 규정은 이 스크립트를 **source** 해서 팀 코드를 실행한다:
#
#     AMET_PROFILE=vehicle AMET_ENABLE_MOTION=true \
#       source /home/physicar/physicar_ws/run.sh
#
# 그래서 두 가지를 지킨다. 첫째, source 됐을 때 절대 `exit` 하지 않는다 —
# 예전 판은 끝에서 `exit` 를 불러 운영자의 셸을 통째로 닫았다. 둘째, 동작을
# 인자가 아니라 **환경변수**로 고른다.
#
#   AMET_PROFILE          vehicle(기본) | sim
#   AMET_ENABLE_MOTION    false(기본) | true      <- true 라야 바퀴가 돈다
#   AMET_ROAD_SOURCE      sem(기본) | cv
#   AMET_TRAFFIC_LIGHT    roi(기본) | off | wontae
#   AMET_START_TIMEOUT    신호등을 몇 초 기다릴지. -1=초록까지 무한정(본주행)
#   AMET_ROI_PRESET       current(기본) | wide | wider
#   AMET_CRUISE_SPEED / AMET_MAXIMUM_SPEED / AMET_MINIMUM_SPEED
#   AMET_ENABLE_AVOIDANCE true(기본) | false
#   AMET_EXTRA            런치에 그대로 붙일 추가 인자 (예: "corner_inside_deg:=0")
#
# 본주행 한 줄:
#     AMET_ENABLE_MOTION=true AMET_START_TIMEOUT=-1 source ./run.sh

_amet_sourced=0
# shellcheck disable=SC2128
if [[ "${BASH_SOURCE}" != "${0}" ]]; then _amet_sourced=1; fi

_amet_run() (
  set -euo pipefail

  local workspace_root
  workspace_root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

  local profile="${AMET_PROFILE:-vehicle}"
  local enable_motion="${AMET_ENABLE_MOTION:-false}"
  local road_source="${AMET_ROAD_SOURCE:-sem}"
  local traffic_light="${AMET_TRAFFIC_LIGHT:-roi}"
  local roi_preset="${AMET_ROI_PRESET:-current}"
  local ros_domain_id="${ROS_DOMAIN_ID:-0}"
  local simulator_wait_sec="${SIMULATOR_WAIT_SEC:-5}"
  local -a child_pids=()
  local cleanup_started=false

  # shellcheck disable=SC2317
  cleanup() {
    trap - EXIT INT TERM
    [[ "${cleanup_started}" == true ]] && return
    cleanup_started=true
    ((${#child_pids[@]} == 0)) && return
    echo
    echo "AMET 노드를 정지합니다..."
    for pid in "${child_pids[@]}"; do
      kill -0 "${pid}" 2>/dev/null && kill -INT "${pid}" 2>/dev/null || true
    done
    wait "${child_pids[@]}" 2>/dev/null || true
  }
  trap cleanup EXIT INT TERM

  case "${profile}" in
    vehicle|sim) ;;
    *) echo "AMET_PROFILE 은 vehicle 또는 sim 이어야 합니다: ${profile}" >&2; return 1 ;;
  esac
  case "${enable_motion}" in
    true|false) ;;
    *) echo "AMET_ENABLE_MOTION 은 true 또는 false 여야 합니다: ${enable_motion}" >&2; return 1 ;;
  esac

  if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    echo "ROS 2 Jazzy 를 찾을 수 없습니다: /opt/ros/jazzy/setup.bash" >&2
    return 1
  fi
  if [[ ! -f "${workspace_root}/install/setup.bash" ]]; then
    echo "워크스페이스가 빌드되어 있지 않습니다: ${workspace_root}/install/setup.bash" >&2
    echo "  colcon build --symlink-install" >&2
    return 1
  fi

  # 스택이 두 번 뜨면 bev_node 가 포트 5000 을 못 잡고 죽는다. 그러면 제어가
  # 경로를 못 받아 차가 서 있기만 하는데, 원인이 전혀 드러나지 않는다.
  local -a stale_pids=()
  mapfile -t stale_pids < <(pgrep -f "amet_perception/bev_node|amet_perception/road_sem_node|amet_lidar_perception/lidar_obstacle_node|amet_planning_control/control_node" 2>/dev/null || true)
  if ((${#stale_pids[@]} > 0)); then
    if [[ "${FORCE_RESTART:-0}" == "1" ]]; then
      echo "[0] 이미 떠 있는 스택을 종료합니다 (${stale_pids[*]})"
      kill -TERM "${stale_pids[@]}" 2>/dev/null || true
      sleep 3
      kill -KILL "${stale_pids[@]}" 2>/dev/null || true
      sleep 1
    else
      echo "AMET 노드가 이미 실행 중입니다 (pid: ${stale_pids[*]})." >&2
      echo "그 터미널에서 Ctrl+C 로 멈추거나, 자동 재시작:" >&2
      echo "  FORCE_RESTART=1 source ./run.sh" >&2
      return 1
    fi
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

  local -a launch_args=(
    "profile:=${profile}"
    "enable_motion:=${enable_motion}"
    "road_source:=${road_source}"
    "traffic_light_source:=${traffic_light}"
    "roi_preset:=${roi_preset}"
  )
  # 비어 있는 값은 넘기지 않는다 — 런치가 빈 문자열을 "config 값 그대로"로 읽는다.
  [[ -n "${AMET_START_TIMEOUT:-}" ]] && launch_args+=("start_timeout_sec:=${AMET_START_TIMEOUT}")
  [[ -n "${AMET_CRUISE_SPEED:-}" ]] && launch_args+=("cruise_speed_mps:=${AMET_CRUISE_SPEED}")
  [[ -n "${AMET_MAXIMUM_SPEED:-}" ]] && launch_args+=("maximum_speed_mps:=${AMET_MAXIMUM_SPEED}")
  [[ -n "${AMET_MINIMUM_SPEED:-}" ]] && launch_args+=("minimum_speed_mps:=${AMET_MINIMUM_SPEED}")
  [[ -n "${AMET_ENABLE_AVOIDANCE:-}" ]] && launch_args+=("enable_avoidance:=${AMET_ENABLE_AVOIDANCE}")
  if [[ -n "${AMET_EXTRA:-}" ]]; then
    # shellcheck disable=SC2206
    launch_args+=(${AMET_EXTRA})
  fi

  if [[ "${profile}" == "sim" ]]; then
    if pgrep -f "physicar_bringup sim.launch.py" >/dev/null 2>&1 \
       || pgrep -x "gz" >/dev/null 2>&1 || pgrep -f "^gz sim" >/dev/null 2>&1; then
      echo "[1/2] 시뮬레이터가 이미 실행 중입니다; 건너뜁니다."
    else
      echo "[1/2] 시뮬레이터와 ROS-GZ 브리지를 시작합니다..."
      ros2 launch physicar_bringup sim.launch.py &
      child_pids+=("$!")
      sleep "${simulator_wait_sec}"
      if ! kill -0 "${child_pids[-1]}" 2>/dev/null; then
        echo "시뮬레이터가 초기화 전에 종료됐습니다." >&2
        return 1
      fi
    fi
  fi

  echo "[2/2] AMET 인지·계획·제어를 시작합니다..."
  echo "      ${launch_args[*]}"
  ros2 launch amet_bringup amet.launch.py "${launch_args[@]}" &
  child_pids+=("$!")

  echo
  echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID} 로 실행 중입니다."
  if [[ "${enable_motion}" == "true" ]]; then
    echo "*** 바퀴가 돕니다. 비상정지를 손에 두십시오. ***"
  else
    echo "모터는 잠겨 있습니다 (AMET_ENABLE_MOTION=true 라야 돕니다)."
  fi
  echo "Ctrl+C 한 번으로 전체를 멈춥니다."

  wait -n "${child_pids[@]}" || true
  echo "런치 프로세스 하나가 종료됐습니다; 나머지를 정지합니다." >&2
)

_amet_run "$@"
_amet_status=$?
unset -f _amet_run
# source 됐을 때 exit 하면 운영자의 셸이 닫힌다. 규정이 source 를 요구하므로
# 여기서 반환값만 남기고 빠진다.
if ((_amet_sourced)); then
  unset _amet_sourced
  return "${_amet_status}" 2>/dev/null || true
else
  unset _amet_sourced
  exit "${_amet_status}"
fi
