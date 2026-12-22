#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${repo_root}"

set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
set -u
set +u
# shellcheck disable=SC1091
source install/setup.bash
set -u

export ROS_DOMAIN_ID="${AMET_TEST_ROS_DOMAIN_ID:-42}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
log_file="${TMPDIR:-/tmp}/amet-mock-e2e.log"
setsid ros2 launch amet_bringup amet.launch.py profile:=mock enable_motion:=true \
  mock_stop_after_sec:=4.0 start_timeout_sec:=0 lane_loss_creep_speed_mps:=0 \
  >"${log_file}" 2>&1 &
launch_pid=$!
cleanup() {
  kill -INT -- "-${launch_pid}" 2>/dev/null || true
  for _ in {1..30}; do
    kill -0 "${launch_pid}" 2>/dev/null || break
    sleep 0.1
  done
  if kill -0 "${launch_pid}" 2>/dev/null; then
    kill -TERM -- "-${launch_pid}" 2>/dev/null || true
  fi
  for _ in {1..20}; do
    kill -0 "${launch_pid}" 2>/dev/null || break
    sleep 0.1
  done
  if kill -0 "${launch_pid}" 2>/dev/null; then
    kill -KILL -- "-${launch_pid}" 2>/dev/null || true
  fi
  wait "${launch_pid}" 2>/dev/null || true
}
trap cleanup EXIT

if ! timeout 25 ros2 run amet_bringup e2e_probe; then
  echo "Mock E2E failed. Launch output:" >&2
  tail -100 "${log_file}" >&2
  exit 1
fi
