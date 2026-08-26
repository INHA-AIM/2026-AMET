#!/usr/bin/env bash
# 2026 AMET 대회 공식 진입점 shim.
#
# OT 자료에 명시된 공식 실행 명령은 다음 한 줄이다.
#
#   source /home/physicar/physicar_ws/run.sh
#
# 이 파일은 그 위치에 설치되어, 팀 저장소(2026-AMET)의 run.sh 를 찾아 그대로
# 실행하기만 한다. 파이프라인 로직은 저장소 run.sh 한 곳에만 두어 워크스페이스
# 루트 사본이 낡아 조용히 실패하는 일을 막는다.
#
#   저장소 원본 : 2026-AMET/scripts/ws_entrypoint.sh
#   설치 방법   : 2026-AMET/scripts/install_ws_entrypoint.sh
#
# source 되어도 운영진 셸을 exit 하지 않으며, set -e/-u 를 셸에 남기지 않는다.
# 실행 결과는 AMET_LAST_STATUS 에 남는다.

# --- 이 파일 자신의 절대 경로 -------------------------------------------------
# bash 는 BASH_SOURCE, zsh 는 $0 가 source 된 파일을 가리킨다.
if [ -n "${BASH_SOURCE+set}" ]; then
  _amet_shim_self="${BASH_SOURCE}"
else
  _amet_shim_self="$0"
fi
_amet_shim_dir="$(cd "$(dirname "${_amet_shim_self}")" 2>/dev/null && pwd)"
[ -n "${_amet_shim_dir}" ] || _amet_shim_dir="/home/physicar/physicar_ws"

# --- 저장소 run.sh 찾기 -------------------------------------------------------
_amet_shim_target=""
_amet_shim_try() {
  [ -f "$1" ] || return 1
  # shim 자기 자신은 후보에서 제외한다(무한 재귀 방지).
  [ "$1" != "${_amet_shim_dir}/run.sh" ] || return 1
  # 진짜 파이프라인 스크립트만 받아들인다.
  grep -q '_amet_run' "$1" 2>/dev/null || return 1
  _amet_shim_target="$1"
}

if [ -n "${AMET_REPO_DIR:-}" ]; then
  _amet_shim_try "${AMET_REPO_DIR}/run.sh"
fi
[ -n "${_amet_shim_target}" ] || _amet_shim_try "${_amet_shim_dir}/2026-AMET/run.sh"
[ -n "${_amet_shim_target}" ] || _amet_shim_try "${_amet_shim_dir}/src/2026-AMET/run.sh"
if [ -z "${_amet_shim_target}" ]; then
  # 저장소를 다른 이름으로 클론한 경우까지 대비한 마지막 탐색.
  # glob 대신 find 를 쓴다(zsh 의 nomatch 오류 회피).
  while IFS= read -r _amet_shim_cand; do
    [ -n "${_amet_shim_cand}" ] || continue
    _amet_shim_try "${_amet_shim_cand}" && break
  done <<EOF
$(find "${_amet_shim_dir}" -mindepth 2 -maxdepth 3 -name run.sh -type f \
     -not -path '*/log/*' -not -path '*/build/*' -not -path '*/install/*' \
     2>/dev/null | sort)
EOF
fi

# --- 위임 실행 ----------------------------------------------------------------
if [ -z "${_amet_shim_target}" ]; then
  echo "AMET: 팀 저장소의 run.sh 를 찾지 못했습니다." >&2
  echo "  기본 확인 위치: ${_amet_shim_dir}/2026-AMET/run.sh" >&2
  echo "  저장소 위치가 다르면 AMET_REPO_DIR 로 지정하세요:" >&2
  echo "    AMET_REPO_DIR=/path/to/2026-AMET source ${_amet_shim_dir}/run.sh" >&2
  AMET_LAST_STATUS=1
else
  echo "AMET: ${_amet_shim_target}"
  if [ -n "${BASH_VERSION:-}" ]; then
    # shellcheck disable=SC1090
    . "${_amet_shim_target}"
    AMET_LAST_STATUS=$?
  else
    # 저장소 run.sh 는 bash 전용이다. zsh 등에서 source 된 경우에는
    # 운영진 셸을 건드리지 않도록 bash 자식 프로세스로 실행한다.
    bash "${_amet_shim_target}"
    AMET_LAST_STATUS=$?
  fi
fi

unset -f _amet_shim_try 2>/dev/null
unset _amet_shim_self _amet_shim_dir _amet_shim_target _amet_shim_cand _amet_status 2>/dev/null

# 실행 파일로 직접 돌렸을 때만 exit 한다. source 면 return 해서 셸을 유지한다.
if [ -n "${BASH_VERSION:-}" ] && [ "${BASH_SOURCE}" = "$0" ]; then
  exit "${AMET_LAST_STATUS}"
fi
return "${AMET_LAST_STATUS}" 2>/dev/null || true
