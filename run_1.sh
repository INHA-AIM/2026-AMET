#!/usr/bin/env bash

# 신호등이 없거나 안 들어올 때 거동만 시험하는 진입점.
#
#   ./run_1.sh
#   source /home/physicar/physicar_ws/run_1.sh
#
# run.sh 와 완전히 같은 파이프라인이며, 출발 조건 두 가지만 다르다.
#
#   AMET_START_DETECTOR=false     신호등 인지 노드를 띄우지 않는다
#   AMET_START_TIMEOUT_SEC=0.0    출발 게이트를 처음부터 열어둔다
#
# 나머지는 그대로다. 모터는 켜져 있고(AMET_ENABLE_MOTION 기본 true), 센서 stale
# 정지, 전방 장애물 감속·회피, 속도·조향 제한 같은 안전 로직도 전부 살아 있다.
#
# 출발 게이트가 열려 있으므로 차선과 odometry 가 유효해지는 즉시 차가 움직인다.
# 실차에서는 바퀴를 띄우거나 사람이 비상정지를 잡을 수 있는 상태에서 실행한다.
# 정지 상태로 인지·경로만 보고 싶으면 모터를 끈다.
#
#   AMET_ENABLE_MOTION=false ./run_1.sh
#
# 대회 본선에서는 반드시 run.sh 를 쓴다. 이 파일은 연습·시험 전용이다.

# 이미 지정된 값이 있으면 존중한다. 그래야 위 예시처럼 한 항목만 덮어쓸 수 있다.
export AMET_START_DETECTOR="${AMET_START_DETECTOR:-false}"
export AMET_START_TIMEOUT_SEC="${AMET_START_TIMEOUT_SEC:-0.0}"

_amet_run1_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "run_1.sh: 신호등 없이 시험 주행 (detector=${AMET_START_DETECTOR}, start gate=즉시 개방)"

# exec 이 아니라 source 다. exec 으로 바꾸면 이 파일을 source 한 운영진 셸이
# 통째로 교체되어 Ctrl+C 뒤 터미널이 사라진다.
# shellcheck disable=SC1091
. "${_amet_run1_dir}/run.sh"
_amet_run1_status=$?

unset _amet_run1_dir _amet_status

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  exit "${_amet_run1_status}"
fi
return "${_amet_run1_status}"
