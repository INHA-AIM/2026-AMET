#!/usr/bin/env bash
# 실차에서 road Sem 의 **연산량**을 스레드 수를 바꿔가며 잰다.
#
#   ./tools/perception/vehicle_logging/road_sem_thread_sweep.sh
#   THREADS="1 2 3 4" SECONDS_PER_RUN=40 ./…/road_sem_thread_sweep.sh
#
# 왜 스레드를 쓸어보나
# --------------------
# NCNN 스레드 수가 **가용 코어보다 많으면 스핀 대기로 10 배 넘게 느려진다.**
# 코드스페이스에서 320 ms 였던 것이 스레드 1 에서 21 ms 였다(s2-runbook 6.6).
# Pi 는 코어가 적고 다른 노드와 나눠 쓰므로, 한가한 상태의 값은 의미가 적다.
#
# **다른 노드를 모두 띄운 상태에서 잰다.** 그게 실제 주행 조건이다.
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
cd "${repo_root}"

model="${MODEL_PATH:-${repo_root}/models/road_segmentation/v4_real_mix/best_ncnn_model}"
params="${PARAMS_FILE:-${repo_root}/config/vehicle/road_sem.yaml}"
threads_list="${THREADS:-1 2 3 4}"
run_sec="${SECONDS_PER_RUN:-40}"
out_dir="${OUT_DIR:-${repo_root}/data/vehicle_logs}"

[[ -d "${model}" ]] || { echo "모델이 없다: ${model}" >&2; exit 1; }
[[ -f "${params}" ]] || { echo "설정이 없다: ${params}" >&2; exit 1; }
mkdir -p "${out_dir}"

stamp="$(date +%Y%m%d_%H%M%S)"
report="${out_dir}/road_sem_thread_sweep_${stamp}.txt"

nproc_total="$(nproc)"
echo "코어 ${nproc_total}개 / 스레드 후보: ${threads_list} / 회당 ${run_sec}초" | tee "${report}"
echo "모델 ${model}" | tee -a "${report}"
echo | tee -a "${report}"

for threads in ${threads_list}; do
  echo "── ncnn_threads=${threads}" | tee -a "${report}"
  log="$(mktemp)"
  ros2 run amet_perception road_sem_node --ros-args \
    --params-file "${params}" \
    -p model_path:="${model}" \
    -p ncnn_threads:="${threads}" \
    -p latency_log_period_sec:=10.0 \
    > "${log}" 2>&1 &
  node_pid=$!

  # 모델 적재 + 워밍업을 기다린 뒤부터 센다
  for _ in $(seq 60); do
    grep -q "loading semantic model" "${log}" && break
    sleep 1
  done
  sleep "${run_sec}"
  # `ros2 run`은 래퍼(node_pid)가 실제 노드를 자식 프로세스로 띄운다. 래퍼만 kill하면
  # 진짜 road_sem_node는 고아로 남아 다음 스레드 수 측정과 CPU를 나눠 써서 이후
  # 결과를 전부 오염시킨다(실측 확인, 2026-08-25) — 자식부터 먼저 죽인다.
  pkill -TERM -P "${node_pid}" 2>/dev/null || true
  kill "${node_pid}" 2>/dev/null || true
  wait "${node_pid}" 2>/dev/null || true
  # 자식이 실제로 죽을 때까지 기다린다 — wait는 래퍼만 reap하므로 자식 종료를 보장하지 않는다.
  for _ in $(seq 20); do
    pgrep -f "lib/amet_perception/road_sem_node" > /dev/null || break
    sleep 0.5
  done

  # 마지막 요약 두 개를 남긴다 — 첫 구간은 적재 여파가 섞인다
  if grep -q "processed_fps" "${log}"; then
    grep -o '{"processed_fps".*}' "${log}" | tail -2 | sed 's/^/    /' | tee -a "${report}"
  else
    echo "    요약이 없다 — 카메라가 들어오고 있는지 본다" | tee -a "${report}"
    tail -3 "${log}" | sed 's/^/    /' | tee -a "${report}"
  fi
  rm -f "${log}"
  echo | tee -a "${report}"
done

cat <<'TXT' | tee -a "${report}"
── 읽는 법 ──────────────────────────────────────────────
  total_ms_median   15 fps 예산은 66.7 ms 다
  processed_fps     10 미만이면 노드가 스스로 경고를 띄운다
  keep_ratio        1.0 이 아니면 프레임을 흘리고 있다
  inter_publish_p95_ms / max_gap_ms
                    제어가 실제로 느끼는 것은 **간격**이다.
                    중앙값이 좋아도 간격이 튀면 조향이 끊긴다
  fallback_rate     CV 로 떨어진 비율. 높으면 모델이 실차에서 안 먹는 것이다
  semantic_invalid_rate
                    gate 를 못 넘은 비율. fallback 과 함께 본다

  **가장 좋은 스레드 수를 고르되, 다른 노드를 모두 띄운 상태의 값으로 고른다.**
TXT
echo
echo "기록: ${report}"
