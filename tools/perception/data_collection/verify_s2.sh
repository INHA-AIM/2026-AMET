#!/usr/bin/env bash
# S2 수집 파이프라인의 미검증 가정(U1~U4)을 한 번에 점검한다.
#
#   source /opt/ros/jazzy/setup.bash && source install/setup.bash
#   ./tools/perception/data_collection/verify_s2.sh
#
# 사전에 두 노드가 떠 있어야 한다.
#   ros2 run amet_perception camera_pose_hold    --ros-args --params-file config/sim/system.yaml
#   ros2 run amet_perception sim_truth_publisher --ros-args --params-file config/sim/system.yaml
#
# 이 스크립트는 읽기만 하고 아무것도 바꾸지 않는다. 결과를 그대로 복사해 팀에 공유하면 된다.
# 배경과 실패 시 조치는 docs/perception-s2-runbook.md §4.
set -uo pipefail   # -e 없음: 한 항목이 실패해도 나머지를 계속 점검한다

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
COMPETITION_WORLD_ID="71e69ee938032295503bfed557fde18c"

pass=0; fail=0; warn=0
ok()   { echo "  [OK]   $*"; pass=$((pass+1)); }
bad()  { echo "  [실패] $*"; fail=$((fail+1)); }
note() { echo "  [확인] $*"; warn=$((warn+1)); }

section() { echo; echo "── $* ──────────────────────────────────────────"; }

echo "S2 실증 점검 — $(date '+%Y-%m-%d %H:%M:%S')"
echo "repo: $REPO_ROOT ($(git -C "$REPO_ROOT" rev-parse --short HEAD 2>/dev/null || echo unknown))"

# ── 사전 조건 ────────────────────────────────────────────────
section "사전 조건"

TOPIC_LIST="$(ros2 topic list 2>/dev/null || true)"
if [[ -z "$TOPIC_LIST" ]]; then
  bad "ros2 topic list 실패. source 와 ROS_DOMAIN_ID 를 확인하세요."
  echo; echo "이후 점검을 진행할 수 없습니다."; exit 1
fi
ok "ros2 topic list ($(wc -l <<<"$TOPIC_LIST") 개)"

for t in /camera/image_raw/compressed /joint_states \
         /camera_pose_hold/locked \
         /sim_truth_publisher/vehicle_pose /sim_truth_publisher/objects; do
  if grep -qx "$t" <<<"$TOPIC_LIST"; then ok "토픽 존재 $t"; else bad "토픽 없음 $t"; fi
done

# ── 월드 확인 ────────────────────────────────────────────────
section "월드 (대회 월드가 맞는가)"

WORLD_API="$(curl -s --max-time 5 http://localhost/sim/api/world 2>/dev/null || true)"
if [[ -z "$WORLD_API" ]]; then
  bad "시뮬 API 응답 없음 (http://localhost/sim/api/world)"
else
  WID="$(python3 -c 'import json,sys;print(json.loads(sys.stdin.read()).get("world_id",""))' \
          <<<"$WORLD_API" 2>/dev/null || echo '')"
  if [[ "$WID" == "$COMPETITION_WORLD_ID" ]]; then
    ok "대회 월드 ($WID)"
  elif [[ -n "$WID" ]]; then
    bad "대회 월드가 아니다: $WID  (기대: $COMPETITION_WORLD_ID)"
  else
    bad "world_id 를 읽지 못했다: ${WORLD_API:0:120}"
  fi
fi

# ── U1: echo 출력 형식 ───────────────────────────────────────
section "U1  ros2 topic echo --field 출력 형식"
echo "  (배포판마다 다르다. 아래 원문을 그대로 보고해 주세요)"

WORLD_RAW="$(timeout 10 ros2 topic echo /sim_truth_publisher/world std_msgs/msg/String \
              --once --field data 2>/dev/null || true)"
echo "  --- world 원문 (cat -A) ---"
if [[ -n "$WORLD_RAW" ]]; then
  cat -A <<<"$WORLD_RAW" | sed 's/^/    /' | head -5
else
  echo "    (비어 있음)"
fi

LOCKED_RAW="$(timeout 10 ros2 topic echo /camera_pose_hold/locked std_msgs/msg/Bool \
               --once --field data 2>/dev/null || true)"
echo "  --- locked 원문 (cat -A) ---"
if [[ -n "$LOCKED_RAW" ]]; then
  cat -A <<<"$LOCKED_RAW" | sed 's/^/    /' | head -5
else
  echo "    (비어 있음)"
fi

# 파서가 실제 출력을 소화하는지 — 이게 U1 의 통과 조건이다
export REPO_ROOT
PARSED="$(REPO_ROOT="$REPO_ROOT" WORLD_RAW="$WORLD_RAW" python3 -c '
import os, sys
sys.path.insert(0, os.path.join(os.environ["REPO_ROOT"], "tools/perception/data_collection"))
from session_meta import parse_echoed_json
w = parse_echoed_json(os.environ.get("WORLD_RAW"))
print(w.get("world_id", "") if isinstance(w, dict) else "")
' 2>/dev/null || echo '')"

if [[ "$PARSED" == "$COMPETITION_WORLD_ID" ]]; then
  ok "session_meta.py 가 world 출력을 정상 파싱"
elif [[ -n "$PARSED" ]]; then
  bad "파싱은 됐으나 world_id 가 다르다: $PARSED"
else
  bad "session_meta.py 가 world 출력을 파싱하지 못했다 — 위 원문을 보고해 주세요"
fi

if grep -qiw 'true' <<<"$LOCKED_RAW"; then
  ok "locked = true (카메라 자세 정합)"
elif grep -qiw 'false' <<<"$LOCKED_RAW"; then
  bad "locked = false — 카메라 자세가 목표에서 벗어나 있다"
else
  bad "locked 판정 불가 — 위 원문을 보고해 주세요"
fi

# ── U2: 폴링률 ───────────────────────────────────────────────
section "U2  폴링률 (20 Hz 가 유지되는가)"

for t in /sim_truth_publisher/vehicle_pose /sim_truth_publisher/objects; do
  HZ="$(timeout 12 ros2 topic hz "$t" 2>/dev/null | grep -m1 'average rate' || true)"
  if [[ -n "$HZ" ]]; then
    ok "$t  ${HZ#*average rate: }"
  else
    bad "$t  rate 측정 실패 (발행이 없는 듯)"
  fi
done
note "sim_truth_publisher 터미널의 '폴링률' 로그도 10초 이상 관찰해 목표 미달 표시를 확인하세요"

# ── U4: /clock ───────────────────────────────────────────────
section "U4  /clock"

if grep -qx '/clock' <<<"$TOPIC_LIST"; then
  CHZ="$(timeout 8 ros2 topic hz /clock 2>/dev/null | grep -m1 'average rate' || true)"
  if [[ -n "$CHZ" ]]; then ok "/clock ${CHZ#*average rate: }"; else bad "/clock 발행 없음"; fi
else
  bad "/clock 토픽 없음 — use_sim_time: true 인데 시계가 안 선다"
fi

# ── U3: 시계 정합 (짧은 bag) ─────────────────────────────────
section "U3  시계 정합 (10초 수집 후 검사)"

PROBE_DIR="$(mktemp -d)"
TMPBAG="$PROBE_DIR/probe"
RECLOG="$PROBE_DIR/record.log"

# stdin 을 끊는 </dev/null 이 핵심이다. ros2 bag record 는 stdin 이 터미널이면
# 키보드 제어(SPACE 일시정지)를 켜려고 터미널 설정을 만지는데, timeout 은 자식을
# 별도(백그라운드) 프로세스 그룹에 두기 때문에 거기서 멈춘다 — 로그 한 줄 없이 12초를
# 보내고 bag 디렉터리도 안 생긴다. 2026-08-21 에 이걸로 U3 가 두 번 실패했다.
# (timeout --foreground 도 같은 효과지만, 키보드 제어는 어차피 필요 없다.)
# 출력도 버리지 않고 로그로 남겨 실패 원인을 볼 수 있게 하고, 한 번 재시도한다.
rec_rc=0
for attempt in 1 2; do
  echo "  10초간 임시 수집 중... (시도 $attempt/2)"
  timeout 12 ros2 bag record -o "$TMPBAG" \
    /camera/image_raw/compressed /joint_states \
    /sim_truth_publisher/vehicle_pose /sim_truth_publisher/objects \
    >"$RECLOG" 2>&1 </dev/null
  rec_rc=$?   # 124 = timeout 이 12초 뒤 끊은 것. 정상이다
  [[ -d "$TMPBAG" ]] && break
  echo "  레코더가 bag 을 만들지 못했다 (종료코드 $rec_rc)"
done

if [[ -d "$TMPBAG" ]]; then
  echo
  python3 "$REPO_ROOT/tools/perception/data_collection/check_bag.py" "$TMPBAG" 2>&1 | sed 's/^/    /'
  rc=${PIPESTATUS[0]}
  if [[ "$rc" == "0" ]]; then ok "시계 정합 및 매칭 간격 통과"; else bad "check_bag.py 실패 (위 내용 참고)"; fi
else
  bad "임시 bag 생성 실패 (ros2 bag record 종료코드 $rec_rc) — 아래 원문 참고"
  echo "  --- ros2 bag record 출력 (마지막 15줄) ---"
  if [[ -s "$RECLOG" ]]; then
    tail -15 "$RECLOG" | sed 's/^/    /'
  else
    echo "    (출력 없음 — 레코더가 로그 한 줄도 남기지 못했다)"
  fi
  echo "  메시지를 하나도 못 받으면 ros2bag 이 빈 디렉터리를 스스로 지운다."
  echo "  손으로 다시 돌려보려면:"
  echo "    ros2 bag record -o /tmp/probe /camera/image_raw/compressed /joint_states \\"
  echo "      /sim_truth_publisher/vehicle_pose /sim_truth_publisher/objects"
  echo "    python3 tools/perception/data_collection/check_bag.py /tmp/probe"
fi
rm -rf "$PROBE_DIR"

# ── 요약 ─────────────────────────────────────────────────────
section "요약"
echo "  통과 $pass · 실패 $fail · 확인필요 $warn"
echo
if (( fail )); then
  echo "실패 항목이 있습니다. docs/perception-s2-runbook.md §4 의 조치를 따르고,"
  echo "위 출력을 그대로 공유해 주세요."
  exit 1
fi
echo "전부 통과했습니다. S3(자동 라벨 생성)로 넘어갈 수 있습니다."
