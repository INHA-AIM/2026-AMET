#!/usr/bin/env bash
# OT 공식 실행 경로(/home/physicar/physicar_ws/run.sh)에 진입점 shim 을 설치한다.
#
#   ./scripts/install_ws_entrypoint.sh              # 기본 경로에 설치
#   ./scripts/install_ws_entrypoint.sh /other/ws    # 다른 워크스페이스 루트에 설치
#
# 기존 파일이 있으면 run.sh.bak-<타임스탬프> 로 백업한다. 차량을 새로 세팅한
# 뒤 한 번만 실행하면 되고, 이후 저장소 run.sh 수정은 자동으로 반영된다.
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
workspace_root="${1:-/home/physicar/physicar_ws}"
source_file="${repo_root}/scripts/ws_entrypoint.sh"
target_file="${workspace_root}/run.sh"

if [[ ! -f "${source_file}" ]]; then
  echo "shim 원본을 찾을 수 없습니다: ${source_file}" >&2
  exit 1
fi
if [[ ! -d "${workspace_root}" ]]; then
  echo "워크스페이스 디렉터리가 없습니다: ${workspace_root}" >&2
  exit 1
fi
if [[ "$(cd "$(dirname "${target_file}")" && pwd)" == "${repo_root}" ]]; then
  echo "저장소 자신의 run.sh 를 덮어쓸 수 없습니다: ${target_file}" >&2
  exit 1
fi

if [[ -e "${target_file}" ]]; then
  if cmp -s "${source_file}" "${target_file}"; then
    echo "이미 최신 shim 입니다: ${target_file}"
    exit 0
  fi
  backup="${target_file}.bak-$(date +%Y%m%d-%H%M%S)"
  cp -p "${target_file}" "${backup}"
  echo "기존 파일 백업: ${backup}"
fi

install -m 0755 "${source_file}" "${target_file}"
echo "설치 완료: ${target_file} -> ${repo_root}/run.sh"
echo
echo "대회 실행 명령:"
echo "  source ${target_file}"
