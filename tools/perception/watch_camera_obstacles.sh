#!/usr/bin/env bash
# 시뮬에서 카메라 장애물 출력을 **눈으로** 확인한다.
#
#   ./tools/perception/watch_camera_obstacles.sh                 # 기본(hybrid, 3 m)
#   ./tools/perception/watch_camera_obstacles.sh ground 2.0      # 모드·상한 바꿔 비교
#
# 검출기는 이 스크립트가 띄운다. 시뮬(또는 bag 재생)이 카메라를 내보내고 있어야 한다.
# **기존 /obstacles 와 판제에는 손대지 않는다** — 새 토픽만 본다.
set -euo pipefail

mode="${1:-hybrid}"
max_range="${2:-3.0}"
repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "${repo_root}"

model="${MODEL_PATH:-${repo_root}/models/object_detection/v15_refined/best_ncnn_model}"
profile="${PROFILE:-sim}"

if [[ ! -d "${model}" ]]; then
  echo "모델이 없다: ${model}" >&2
  exit 1
fi

echo "모드 ${mode} / 상한 ${max_range} m / 프로파일 ${profile}"
ros2 run amet_perception detector_node --ros-args \
  --params-file "config/${profile}/detector.yaml" \
  -p model_path:="${model}" \
  -p camera_obstacle_range_mode:="${mode}" \
  -p camera_obstacle_max_range_m:="${max_range}" &
detector_pid=$!
trap 'kill "${detector_pid}" 2>/dev/null || true' EXIT INT TERM

echo "검출기 기동을 기다린다 …"
for _ in $(seq 40); do
  ros2 topic list 2>/dev/null | grep -q /amet_detector/camera_obstacles && break
  sleep 1
done

cat <<'TXT'

── 무엇을 보나 ─────────────────────────────────────────────
  /amet_detector/camera_obstacles       콘 좌표 (base_link, +x 전방 +y 좌측)
  /amet_detector/camera_obstacle_diag   왜 버렸는지, 몇 개 받았는지

  * obstacles 가 **가까운 순**인가
  * 콘이 왼쪽에 있을 때 y 가 **양수**인가  ← 부호가 뒤집히면 회피가 반대로 간다
  * 콘이 없을 때 목록이 비는가 (유령 검출)
  * diag 의 rejected 사유가 납득되는가

  거리 비교: range_mode 를 ground/width 로 바꿔 같은 장면을 다시 본다.
──────────────────────────────────────────────────────────

TXT
ros2 topic echo /amet_detector/camera_obstacles
