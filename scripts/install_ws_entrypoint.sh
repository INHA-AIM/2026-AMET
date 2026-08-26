#!/usr/bin/env bash
# OT 공식 실행 경로(/home/physicar/physicar_ws)에 진입점 shim 을 설치한다.
#
#   ./scripts/install_ws_entrypoint.sh              # 기본 경로에 설치
#   ./scripts/install_ws_entrypoint.sh /other/ws    # 다른 워크스페이스 루트에 설치
#
# 같은 shim 을 두 이름으로 설치한다. shim 은 자기 이름을 보고 저장소의 같은 이름
# 스크립트로 위임한다.
#
#   run.sh    대회 본선. 신호등 초록을 확인하고 출발한다.
#   run_1.sh  연습. 신호등 없이 즉시 출발해 거동만 본다.
#
# 기존 파일이 있으면 <이름>.bak-<타임스탬프> 로 백업한다. 차량을 새로 세팅한 뒤
# 한 번만 실행하면 되고, 이후 저장소 스크립트 수정은 자동으로 반영된다.
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
workspace_root="${1:-/home/physicar/physicar_ws}"
source_file="${repo_root}/scripts/ws_entrypoint.sh"

if [[ ! -f "${source_file}" ]]; then
  echo "shim 원본을 찾을 수 없습니다: ${source_file}" >&2
  exit 1
fi
if [[ ! -d "${workspace_root}" ]]; then
  echo "워크스페이스 디렉터리가 없습니다: ${workspace_root}" >&2
  exit 1
fi
workspace_root="$(cd "${workspace_root}" && pwd)"
if [[ "${workspace_root}" == "${repo_root}" ]]; then
  echo "저장소 자신의 스크립트를 덮어쓸 수 없습니다: ${workspace_root}" >&2
  exit 1
fi

for name in run.sh run_1.sh; do
  if [[ ! -f "${repo_root}/${name}" ]]; then
    echo "저장소에 ${name} 이 없습니다: ${repo_root}/${name}" >&2
    exit 1
  fi

  target_file="${workspace_root}/${name}"
  if [[ -e "${target_file}" ]]; then
    if cmp -s "${source_file}" "${target_file}"; then
      echo "이미 최신 shim: ${target_file}"
      continue
    fi
    backup="${target_file}.bak-$(date +%Y%m%d-%H%M%S)"
    cp -p "${target_file}" "${backup}"
    echo "기존 파일 백업: ${backup}"
  fi

  install -m 0755 "${source_file}" "${target_file}"
  echo "설치 완료: ${target_file} -> ${repo_root}/${name}"
done

echo
echo "대회 본선:            source ${workspace_root}/run.sh"
echo "신호등 없이 거동 시험:  ${workspace_root}/run_1.sh"
