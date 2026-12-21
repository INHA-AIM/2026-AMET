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
#   AMET_ENABLE_MOTION    false(기본) | true
#   AMET_ROAD_SOURCE      sem(기본) | cv
#   AMET_TRAFFIC_LIGHT    wontae(기본 — 08-26 실차에서 roi가 안 됨) | off | roi
#   AMET_START_TIMEOUT    신호등을 몇 초 기다릴지(기본 40 — 안 오면 40초 뒤 자동 출발).
#                         -1=초록까지 무한정, 0=신호등 안 봄
#   AMET_ROI_PRESET       current(기본) | wide | wider   신호등 창
#   AMET_HSV_PRESET       measured(기본, 내가 bag 으로 잰 값) | wontae(원태가 손으로 딴 값)
#   AMET_CRUISE_SPEED     기본 0.6 m/s
#   AMET_MAXIMUM_SPEED    기본 0.8 m/s
#   AMET_CONTROLLER_MODE  pure_pursuit(기본) | stanley(rollback)
#   AMET_CORNER_INSIDE_RATIO  0.0(끔) ~ 1.0(안쪽 차로 중심)
#   AMET_MINIMUM_SPEED    비우면 config 값 그대로
#   AMET_ENABLE_AVOIDANCE true(기본) | false
#   AMET_EXTRA            런치에 그대로 붙일 추가 인자
#
# 기본값은 코너 안쪽 블렌딩·경로 메모리·곡률 속도계획·회피를 켠 상태다.
# 속도는 이 스크립트 자체
# 기본값 cruise 0.6 / max 0.8 에서 시작한다(config/system.yaml 값과 무관하게
# 항상 이 값이 적용된다) — AMET_CRUISE_SPEED / AMET_MAXIMUM_SPEED 로 바꾼다.
#
# 본주행 한 줄 (AMET_START_TIMEOUT 기본 40초 — 안 주면 그대로 적용됨):
#     AMET_ENABLE_MOTION=true source ./run.sh
#
# 녹화를 먼저 띄운 다음 이걸 여러 번 재실행한다. 녹화는 -a(전체 토픽)라
# 다시 뜨는 노드의 토픽도 계속 잡고, camera_pose_hold 가 이미 있으면 여기서
# 또 띄우지 않는다.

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
  local traffic_light="${AMET_TRAFFIC_LIGHT:-wontae}"
  local roi_preset="${AMET_ROI_PRESET:-current}"
  local hsv_preset="${AMET_HSV_PRESET:-measured}"
  local cruise_speed="${AMET_CRUISE_SPEED:-0.6}"
  local maximum_speed="${AMET_MAXIMUM_SPEED:-0.8}"
  local ros_domain_id="${ROS_DOMAIN_ID:-0}"
  local simulator_wait_sec="${SIMULATOR_WAIT_SEC:-5}"
  local -a child_pids=()
  local cleanup_started=false

  # shellcheck disable=SC2317
  cleanup() {
    trap - EXIT INT TERM
    [[ "${cleanup_started}" == true ]] && return
    cleanup_started=true
    if ((${#child_pids[@]} > 0)); then
      echo
      echo "AMET 노드를 정지합니다..."
      for pid in "${child_pids[@]}"; do
        kill -0 "${pid}" 2>/dev/null && kill -INT "${pid}" 2>/dev/null || true
      done
      wait "${child_pids[@]}" 2>/dev/null || true
    fi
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

  for pair in "AMET_ENABLE_AVOIDANCE:${AMET_ENABLE_AVOIDANCE:-}"; do
    local name="${pair%%:*}" value="${pair#*:}"
    if [[ -n "${value}" && "${value}" != "true" && "${value}" != "false" ]]; then
      echo "${name} 은 true 또는 false 여야 합니다: ${value}" >&2
      return 1
    fi
  done
  case "${hsv_preset}" in
    measured|wontae) ;;
    *) echo "AMET_HSV_PRESET 은 measured 또는 wontae 여야 합니다: ${hsv_preset}" >&2; return 1 ;;
  esac
  case "${roi_preset}" in
    current|wide|wider) ;;
    *) echo "AMET_ROI_PRESET 은 current|wide|wider 여야 합니다: ${roi_preset}" >&2; return 1 ;;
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
  if ((${#stale_pids[@]} > 0)) || pgrep -f 'amet_(perception|traffic_light)/(traffic_light(_roi)?_node|detector_node)' >/dev/null; then
    echo "다른 AMET 노드가 실행 중입니다. 기존 실행을 종료하고 다시 시도하세요." >&2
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

  # 녹화 스크립트가 camera_pose_hold 를 이미 띄웠으면 런치는 건너뛴다. 둘이
  # 뜨면 같은 이름의 노드가 둘이고, 런치를 내릴 때 녹화 쪽 각도까지 사라진다.
  local start_pose_hold=true
  if ros2 topic list 2>/dev/null | grep -qx "/camera_pose_hold/locked"; then
    start_pose_hold=false
    echo "camera_pose_hold 가 이미 떠 있습니다 (녹화 쪽). 런치에서는 건너뜁니다."
  fi

  local -a launch_args=(
    "profile:=${profile}"
    "enable_motion:=${enable_motion}"
    "road_source:=${road_source}"
    "traffic_light_source:=${traffic_light}"
    "roi_preset:=${roi_preset}"
    "hsv_preset:=${hsv_preset}"
    "start_camera_pose_hold:=${start_pose_hold}"
  )
  # 비어 있는 값은 넘기지 않는다 — 런치가 빈 문자열을 "config 값 그대로"로 읽는다.
  [[ -n "${AMET_START_TIMEOUT:-}" ]] && launch_args+=("start_timeout_sec:=${AMET_START_TIMEOUT}")
  launch_args+=("cruise_speed_mps:=${cruise_speed}")
  launch_args+=("maximum_speed_mps:=${maximum_speed}")
  [[ -n "${AMET_MINIMUM_SPEED:-}" ]] && launch_args+=("minimum_speed_mps:=${AMET_MINIMUM_SPEED}")
  [[ -n "${AMET_ENABLE_AVOIDANCE:-}" ]] && launch_args+=("enable_avoidance:=${AMET_ENABLE_AVOIDANCE}")
  [[ -n "${AMET_CONTROLLER_MODE:-}" ]] && launch_args+=("controller_mode:=${AMET_CONTROLLER_MODE}")
  [[ -n "${AMET_CORNER_INSIDE_RATIO:-}" ]] && launch_args+=("corner_inside_ratio:=${AMET_CORNER_INSIDE_RATIO}")
  if [[ -n "${AMET_EXTRA:-}" ]]; then
    local -a extra
    read -ra extra <<< "$AMET_EXTRA"
    for arg in "${extra[@]}"; do
      case "$arg" in
        profile:=*|enable_motion:=*) echo "AMET_EXTRA cannot override $arg" >&2; return 2 ;;
      esac
    done
    launch_args+=("${extra[@]}")
  fi

  if [[ "${profile}" == "sim" ]]; then
    if pgrep -f "physicar_bringup sim.launch.py" >/dev/null 2>&1 \
       || pgrep -x "gz" >/dev/null 2>&1 || pgrep -f "^gz sim" >/dev/null 2>&1; then
      echo "[1/2] 시뮬레이터가 이미 실행 중입니다; 건너뜁니다."
    else
      ros2 pkg prefix physicar_bringup >/dev/null || {
        echo "physicar_bringup 패키지가 필요합니다. 오프라인 검증은 ./run.sh replay SESSION 을 쓰세요." >&2
        return 1
      }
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

  wait -n "${child_pids[@]}"
  echo "런치 프로세스 하나가 종료됐습니다; 나머지를 정지합니다." >&2
)

if (( _amet_sourced )); then
  _amet_run
  _amet_status=$?
else
  cd "$(dirname "${BASH_SOURCE[0]}")" || exit 1
  case "${1:-help}" in
    help|-h|--help)
      echo "Usage: ./run.sh build | test | mock | replay SESSION | sim | vehicle [--enable-motion]"
      exit 0 ;;
    replay) shift; exec ./scripts/replay.sh "$@" ;;
    vehicle|sim)
      export AMET_PROFILE="$1" AMET_ENABLE_MOTION=false
      if [[ "$1" == vehicle && $# == 2 && "$2" == --enable-motion ]]; then
        export AMET_ENABLE_MOTION=true
      elif (( $# != 1 )); then
        echo "Invalid launch arguments" >&2
        exit 2
      fi
      _amet_run
      _amet_status=$? ;;
    build|test|mock)
      [[ $# == 1 ]] || exit 2
      case "$1" in
        build) exec ./scripts/build.sh ;;
        test) exec ./scripts/check.sh --full ;;
        mock)
          set -e
          # shellcheck disable=SC1091
          source /opt/ros/jazzy/setup.bash
          # shellcheck disable=SC1091
          source install/setup.bash
          export ROS_DOMAIN_ID="${AMET_TEST_ROS_DOMAIN_ID:-42}" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
          exec ros2 launch amet_bringup amet.launch.py profile:=mock enable_motion:=false ;;
      esac ;;
    *) echo "Unknown command. See ./run.sh help" >&2; exit 2 ;;
  esac
fi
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
