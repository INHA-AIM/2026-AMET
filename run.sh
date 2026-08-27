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
#   AMET_ENABLE_MOTION    true(기본) | false      <- 정지 시험은 false 를 명시
#   AMET_ROAD_SOURCE      sem(기본) | cv
#   AMET_TRAFFIC_LIGHT    wontae(기본 — 08-26 실차에서 roi가 안 됨) | off | roi
#   AMET_START_TIMEOUT    신호등을 몇 초 기다릴지(기본 40 — 안 오면 40초 뒤 자동 출발).
#                         -1=초록까지 무한정, 0=신호등 안 봄
#   AMET_ROI_PRESET       current(기본) | wide | wider   신호등 창
#   AMET_HSV_PRESET       measured(기본, 내가 bag 으로 잰 값) | wontae(원태가 손으로 딴 값)
#   AMET_SPEED_GOVERNOR   true(기본) | false   동적 속도 조절기
#   AMET_CORRIDOR_GUARD   true(기본) | false   코리도 거르기(A+B)
#   AMET_CORNER_INSIDE    코너 안쪽 편향 임계(도). 0 이면 항상 도로 중앙
#   AMET_CRUISE_SPEED     기본 0.6 m/s
#   AMET_MAXIMUM_SPEED    기본 0.8 m/s
#   AMET_MINIMUM_SPEED    비우면 config 값 그대로
#   AMET_ENABLE_AVOIDANCE true(기본) | false
#   AMET_EXTRA            런치에 그대로 붙일 추가 인자 (예: "corner_inside_deg:=0")
#   AMET_LABEL            이번 주행의 이름. /amet/run_config 로 bag 에 남는다
#
# 기본값은 **분석해서 추가한 옵션을 모두 켠 상태**다(코너 안쪽 편향, 한 칸씩
# 경유, 회피 마진, 코리도 거르기 A+B, 동적 속도). 속도는 이 스크립트 자체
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
  local enable_motion="${AMET_ENABLE_MOTION:-true}"
  local road_source="${AMET_ROAD_SOURCE:-sem}"
  local traffic_light="${AMET_TRAFFIC_LIGHT:-wontae}"
  local roi_preset="${AMET_ROI_PRESET:-current}"
  local hsv_preset="${AMET_HSV_PRESET:-measured}"
  local label="${AMET_LABEL:-}"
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
        if kill -0 "${pid}" 2>/dev/null; then
          kill -INT "${pid}" 2>/dev/null || true
        fi
      done
      # 종료되지 않는 launch 자식을 무기한 wait 하면 규정 실행 셸까지 붙잡힌다.
      # 최대 5초만 정상 종료를 기다린 뒤 TERM/KILL 순서로 확실히 회수한다.
      local attempt pid alive
      for attempt in {1..50}; do
        alive=false
        for pid in "${child_pids[@]}"; do
          if kill -0 "${pid}" 2>/dev/null; then alive=true; break; fi
        done
        [[ "${alive}" == false ]] && break
        sleep 0.1
      done
      for pid in "${child_pids[@]}"; do
        if kill -0 "${pid}" 2>/dev/null; then
          kill -TERM "${pid}" 2>/dev/null || true
        fi
      done
      sleep 0.5
      for pid in "${child_pids[@]}"; do
        if kill -0 "${pid}" 2>/dev/null; then
          kill -KILL "${pid}" 2>/dev/null || true
        fi
      done
      wait "${child_pids[@]}" 2>/dev/null || true
    fi
    # ros2 launch 가 내려가면 그 밑의 신호등 노드도 같이 죽어서 green_flag 의
    # TRANSIENT_LOCAL 이력도 같이 사라지는 게 보통이지만, 갈무리 도중에
    # 바로 재실행하면 아직 안 죽은 잔여 프로세스를 다음 실행이 물려받을 수
    # 있다. 여기서 한 번 더 확실히 정리해 다음 시도가 항상 깨끗한 상태에서
    # 시작하게 한다.
    local -a leftover
    mapfile -t leftover < <(pgrep -f "amet_perception/traffic_light_node|amet_perception/traffic_light_roi_node|amet_perception/detector_node|amet_traffic_light/traffic_light_node" 2>/dev/null || true)
    if ((${#leftover[@]} > 0)); then
      kill -TERM "${leftover[@]}" 2>/dev/null || true
      sleep 1
      kill -KILL "${leftover[@]}" 2>/dev/null || true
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

  for pair in "AMET_SPEED_GOVERNOR:${AMET_SPEED_GOVERNOR:-}" \
              "AMET_CORRIDOR_GUARD:${AMET_CORRIDOR_GUARD:-}" \
              "AMET_ENABLE_AVOIDANCE:${AMET_ENABLE_AVOIDANCE:-}"; do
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

  # 신호등 노드는 항상 정리한다(FORCE_RESTART 없이도) — 예전에 비교용으로
  # 따로 띄운 traffic_light_roi_node/traffic_light_node/detector_node 가 안
  # 죽은 채 남으면 /traffic_light/green_flag 에 latch 된 지난 주행의 true 를
  # 이번 판제가 구독하자마자 그대로 받아버린다(TRANSIENT_LOCAL 이라 늦게
  # 붙어도 마지막 표본을 즉시 받는다) — start_timeout_sec=-1(초록까지
  # 무한정)이어도 초록 없이 출발하던 사고가 이 경로였다. 이 노드들은 죽여도
  # 안전하고(모터 제어와 무관) 런치가 매번 새로 띄우므로 묻지 않고 정리한다.
  local -a stale_light_pids=()
  mapfile -t stale_light_pids < <(pgrep -f "amet_perception/traffic_light_node|amet_perception/traffic_light_roi_node|amet_perception/detector_node|amet_traffic_light/traffic_light_node" 2>/dev/null || true)
  if ((${#stale_light_pids[@]} > 0)); then
    echo "[0] 남아 있는 신호등/검출기 노드를 정리합니다 (pid: ${stale_light_pids[*]}) — green_flag 래치 초기화"
    kill -TERM "${stale_light_pids[@]}" 2>/dev/null || true
    sleep 1
    kill -KILL "${stale_light_pids[@]}" 2>/dev/null || true
    # DDS 가 죽은 발행자의 TRANSIENT_LOCAL 이력을 놓을 시간을 준다.
    sleep 1
  fi

  set +u
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  if [[ -f /opt/physicar/install/setup.bash ]]; then
    # shellcheck disable=SC1091
    source /opt/physicar/install/setup.bash
  fi
  # 팀 workspace 를 마지막에 올려 같은 이름의 패키지가 있더라도 이번에 빌드한
  # race_yuntae 설치물이 최우선으로 선택되게 한다.
  # shellcheck disable=SC1091
  source "${workspace_root}/install/setup.bash"
  set -u
  export ROS_DOMAIN_ID="${ros_domain_id}"

  # 녹화 스크립트가 camera_pose_hold 를 이미 띄웠으면 런치는 건너뛴다. 둘이
  # 뜨면 같은 이름의 노드가 둘이고, 런치를 내릴 때 녹화 쪽 각도까지 사라진다.
  local start_pose_hold=true
  if ros2 topic list 2>/dev/null | grep -qx "/camera_pose_hold/locked"; then
    start_pose_hold=false
    echo "camera_pose_hold 가 이미 떠 있습니다 (녹화 쪽). 런치에서는 건너뜁니다."
  fi

  # 라벨을 안 주면 설정에서 만들어 준다 — 무명 주행이 bag 에 섞이지 않게.
  if [[ -z "${label}" ]]; then
    label="${profile}/${road_source}/tl-${traffic_light}-${hsv_preset}-${roi_preset}"
    label+="/max${maximum_speed}/cruise${cruise_speed}"
    [[ -n "${AMET_ENABLE_AVOIDANCE:-}" ]] && label+="/avoid-${AMET_ENABLE_AVOIDANCE}"
    [[ -n "${AMET_SPEED_GOVERNOR:-}" ]] && label+="/gov-${AMET_SPEED_GOVERNOR}"
    [[ -n "${AMET_CORRIDOR_GUARD:-}" ]] && label+="/guard-${AMET_CORRIDOR_GUARD}"
    [[ -n "${AMET_CORNER_INSIDE:-}" ]] && label+="/corner${AMET_CORNER_INSIDE}"
    [[ -n "${AMET_EXTRA:-}" ]] && label+="/${AMET_EXTRA// /,}"
  fi

  local -a launch_args=(
    "profile:=${profile}"
    "enable_motion:=${enable_motion}"
    "road_source:=${road_source}"
    "traffic_light_source:=${traffic_light}"
    "roi_preset:=${roi_preset}"
    "hsv_preset:=${hsv_preset}"
    "start_camera_pose_hold:=${start_pose_hold}"
    "run_label:=${label}"
  )
  # 비어 있는 값은 넘기지 않는다 — 런치가 빈 문자열을 "config 값 그대로"로 읽는다.
  [[ -n "${AMET_START_TIMEOUT:-}" ]] && launch_args+=("start_timeout_sec:=${AMET_START_TIMEOUT}")
  launch_args+=("cruise_speed_mps:=${cruise_speed}")
  launch_args+=("maximum_speed_mps:=${maximum_speed}")
  [[ -n "${AMET_MINIMUM_SPEED:-}" ]] && launch_args+=("minimum_speed_mps:=${AMET_MINIMUM_SPEED}")
  [[ -n "${AMET_ENABLE_AVOIDANCE:-}" ]] && launch_args+=("enable_avoidance:=${AMET_ENABLE_AVOIDANCE}")
  [[ -n "${AMET_SPEED_GOVERNOR:-}" ]] && launch_args+=("enable_speed_governor:=${AMET_SPEED_GOVERNOR}")
  [[ -n "${AMET_CORNER_INSIDE:-}" ]] && launch_args+=("corner_inside_deg:=${AMET_CORNER_INSIDE}")
  # 코리도 거르기는 A(곡률)와 B(기억)가 한 쌍이다. A 만 켜면 오히려 나쁘므로
  # (재생에서 조향 포화 13.5 -> 14.4%) 하나의 스위치로 묶어 둔다.
  if [[ "${AMET_CORRIDOR_GUARD:-}" == "false" ]]; then
    launch_args+=("corridor_max_curvature:=0" "corridor_memory_sec:=0")
  elif [[ "${AMET_CORRIDOR_GUARD:-}" == "true" ]]; then
    launch_args+=("corridor_max_curvature:=2.022" "corridor_memory_sec:=0.5")
  fi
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

  echo "[2/2] AMET 인지·계획·제어를 시작합니다...  라벨: ${label}"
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
