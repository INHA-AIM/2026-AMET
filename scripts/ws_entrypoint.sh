#!/usr/bin/env bash
# AMET_WS_ENTRYPOINT_SHIM — 2026 AMET 워크스페이스 진입점 shim.
#
# OT 자료에 명시된 공식 실행 명령은 다음 한 줄이다.
#
#   source /home/physicar/physicar_ws/run.sh
#
# 이 파일은 그 위치에 설치되어, 팀 저장소(2026-AMET)의 같은 이름 스크립트를 찾아
# 그대로 실행하기만 한다. 파이프라인 로직은 저장소 한 곳에만 두어, 워크스페이스
# 루트 사본이 낡아 조용히 실패하는 일을 막는다.
#
# 위임 대상은 이 파일의 이름을 따른다. 따라서 같은 shim 을 두 이름으로 설치한다.
#
#   physicar_ws/run.sh    -> 2026-AMET/run.sh     (대회 본선: 신호등 대기)
#   physicar_ws/run_1.sh  -> 2026-AMET/run_1.sh   (연습: 신호등 없이 즉시 출발)
#
#   저장소 원본 : 2026-AMET/scripts/ws_entrypoint.sh
#   설치 방법   : 2026-AMET/scripts/install_ws_entrypoint.sh
#
# source 되어도 운영진 셸을 exit 하지 않으며, set -e/-u 를 셸에 남기지 않는다.
# 실행 결과는 AMET_LAST_STATUS 에 남는다.

# --- 이 파일 자신의 절대 경로와 이름 ------------------------------------------
# bash 는 BASH_SOURCE, zsh 는 $0 가 source 된 파일을 가리킨다.
if [ -n "${BASH_SOURCE+set}" ]; then
  _amet_shim_self="${BASH_SOURCE}"
else
  _amet_shim_self="$0"
fi
_amet_shim_dir="$(cd "$(dirname "${_amet_shim_self}")" 2>/dev/null && pwd)"
[ -n "${_amet_shim_dir}" ] || _amet_shim_dir="/home/physicar/physicar_ws"
_amet_shim_name="$(basename "${_amet_shim_self}")"
case "${_amet_shim_name}" in
  run.sh|run_1.sh) ;;
  *) _amet_shim_name="run.sh" ;;
esac

# --- 저장소의 같은 이름 스크립트 찾기 -----------------------------------------
_amet_shim_target=""
_amet_shim_try() {
  [ -f "$1" ] || return 1
  # shim 사본은 후보에서 제외한다(무한 재귀 방지).
  grep -q 'AMET_WS_ENTRYPOINT_SHIM' "$1" 2>/dev/null && return 1
  _amet_shim_target="$1"
}

if [ -n "${AMET_REPO_DIR:-}" ]; then
  _amet_shim_try "${AMET_REPO_DIR}/${_amet_shim_name}"
fi
[ -n "${_amet_shim_target}" ] || _amet_shim_try "${_amet_shim_dir}/2026-AMET/${_amet_shim_name}"
[ -n "${_amet_shim_target}" ] || _amet_shim_try "${_amet_shim_dir}/src/2026-AMET/${_amet_shim_name}"
if [ -z "${_amet_shim_target}" ]; then
  # 저장소를 다른 이름으로 클론한 경우까지 대비한 마지막 탐색.
  # glob 대신 find 를 쓴다(zsh 의 nomatch 오류 회피).
  while IFS= read -r _amet_shim_cand; do
    [ -n "${_amet_shim_cand}" ] || continue
    _amet_shim_try "${_amet_shim_cand}" && break
  done <<EOF
$(find "${_amet_shim_dir}" -mindepth 2 -maxdepth 3 -name "${_amet_shim_name}" -type f \
     -not -path '*/log/*' -not -path '*/build/*' -not -path '*/install/*' \
     2>/dev/null | sort)
EOF
fi

# --- 위임 실행 ----------------------------------------------------------------
if [ -z "${_amet_shim_target}" ]; then
  echo "AMET: 팀 저장소의 ${_amet_shim_name} 를 찾지 못했습니다." >&2
  echo "  기본 확인 위치: ${_amet_shim_dir}/2026-AMET/${_amet_shim_name}" >&2
  echo "  저장소 위치가 다르면 AMET_REPO_DIR 로 지정하세요:" >&2
  echo "    AMET_REPO_DIR=/path/to/2026-AMET source ${_amet_shim_dir}/${_amet_shim_name}" >&2
  AMET_LAST_STATUS=1
else
  echo "AMET: ${_amet_shim_target}"
  if [ -n "${BASH_VERSION:-}" ]; then
    # shellcheck disable=SC1090
    . "${_amet_shim_target}"
    AMET_LAST_STATUS=$?
  else
    # 저장소 스크립트는 bash 전용이다. zsh 등에서 source 된 경우에는
    # 운영진 셸을 건드리지 않도록 bash 자식 프로세스로 실행한다.
    bash "${_amet_shim_target}"
    AMET_LAST_STATUS=$?
  fi
fi

unset -f _amet_shim_try 2>/dev/null
unset _amet_shim_self _amet_shim_dir _amet_shim_name _amet_shim_target _amet_shim_cand \
      _amet_status _amet_run1_status 2>/dev/null

# 실행 파일로 직접 돌렸을 때만 exit 한다. source 면 return 해서 셸을 유지한다.
if [ -n "${BASH_VERSION:-}" ] && [ "${BASH_SOURCE}" = "$0" ]; then
  exit "${AMET_LAST_STATUS}"
fi
return "${AMET_LAST_STATUS}" 2>/dev/null || true
