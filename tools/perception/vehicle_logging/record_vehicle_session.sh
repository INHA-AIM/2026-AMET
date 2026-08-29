#!/usr/bin/env bash
# 실차에서 공식 입력 토픽을 bag 으로 남긴다. sim 전용 record_session.sh 와 달리
# 정답(pose/월드) 검증은 하지 않는다 — 실차에는 sim_truth_publisher 가 없어서 정답
# 자체가 존재하지 않는다(docs/vehicle-day1-checklist.md §10.1). 자동 라벨은 못 만들고,
# 이 bag 은 캘리브레이션(틸트 부호·내참·지연 등)과 색 전이 재학습(§10)의 입력으로 쓴다.
#
#   source /opt/ros/jazzy/setup.bash && source install/setup.bash
#   ./tools/perception/vehicle_logging/record_vehicle_session.sh
#
# camera_pose_hold 가 안 떠 있으면 이 스크립트가 자동으로 띄운다(config/system.yaml 의
# tilt_down_deg: 15.0 를 그대로 씀 — docs/vehicle-day1-checklist.md §0). 이미 떠 있으면
# 그대로 쓴다. 수동으로 먼저 띄워도 된다:
#   ros2 run amet_perception camera_pose_hold --ros-args --params-file config/system.yaml &
#
# 환경변수
#   AMET_SESSION_ROOT   세션 저장 루트 (기본 <레포>/data/sessions — data/README.md 참고)
#   LOCATION             coex | space_share (펜스 유무가 달라 별도 시나리오로 다룬다 — docs/operations.md)
#   SCENARIO             시나리오 메모 (예: "콘 6개 예선배치, 출발선 30초 정지")
#   NOTES                자유 메모
#   TAG                  세션 폴더명에 덧붙일 짧은 태그 (예: vehicle_day1)
#   EXCLUDE_TOPICS        추가로 제외할 토픽 (공백 구분). 기본 제외 목록에 덧붙는다.
#                         예: EXCLUDE_TOPICS="/camera/camera_info /diagnostics"
#
# 카메라 자세(15deg 아래) 확인은 건너뛸 수 없다 — 항상 이 각도로 쓰기로 했으므로
# camera_pose_hold 가 없으면 이 스크립트가 자동으로 띄우고 정합을 확인한다.
#
# 토픽은 화이트리스트가 아니라 `ros2 bag record -a`(전체 토픽)로 받는다 — 인지/제어 쪽에서
# 새 토픽을 추가할 때마다 이 스크립트를 고쳐야 했던 걸 없앤다. 녹화 도중 새로 뜨는 토픽도
# 계속 잡힌다(rosbag2 기본 discovery). 제외하는 건 원본 대비 불필요하게 커지는 것만이다
# (아래 EXCLUDE 목록 참고).
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
# 데이터 실체는 레포 안 data/ 로 모은다(.gitignore 제외 대상). 규칙은 data/README.md.
ROOT="${AMET_SESSION_ROOT:-$REPO_ROOT/data/sessions}"
STAMP="$(date +%Y%m%d_%H%M%S)"
STAMP="${STAMP}${TAG:+_${TAG}}"
SESSION="${ROOT}/${STAMP}"

# 기본으로 제외하는 토픽 — 전부 받되 명백히 불필요한 것만 뺀다.
#   /camera/image_raw       compressed 본이 따로 있다. raw 까지 받으면 용량만 두 배다.
#   /rosout                 사람이 읽는 로그 텍스트. 분석에 안 쓴다.
#   /parameter_events       파라미터 변경 이벤트. 분석에 안 쓴다.
EXCLUDE_TOPICS_ARR=(
  /camera/image_raw
  /rosout
  /parameter_events
)
if [[ -n "${EXCLUDE_TOPICS:-}" ]]; then
  # shellcheck disable=SC2206
  EXCLUDE_TOPICS_ARR+=(${EXCLUDE_TOPICS})
fi

# 카메라 프레임과 그때의 카메라 각도가 없으면 나중에 캘리브레이션도 라벨링도 못 한다.
REQUIRED=(
  /camera/image_raw/compressed
  /joint_states
)

die() { echo "ERROR: $*" >&2; exit 1; }

TOPIC_LIST="$(ros2 topic list 2>/dev/null || true)"
[[ -n "$TOPIC_LIST" ]] || die "ros2 topic list 실패. ROS_DOMAIN_ID 와 source 를 확인."

missing=()
for t in "${REQUIRED[@]}"; do
  grep -qx "$t" <<<"$TOPIC_LIST" || missing+=("$t")
done
if (( ${#missing[@]} )); then
  printf 'ERROR: 필수 토픽이 없다:\n' >&2
  printf '  %s\n' "${missing[@]}" >&2
  echo "차량 드라이버(physicar_ws/run.sh)가 떠 있는지 확인." >&2
  exit 1
fi

# 카메라 각도가 틀어진 채 모으면 이후 캘리브레이션·라벨링이 전부 어긋난다.
# camera_pose_hold 는 시뮬 전용이 아니다 — /joint_states 로 실측하는 노드라 실차에서도
# 그대로 쓴다(docs/vehicle-day1-checklist.md §0, §1).
camera_pose_hold_pid=""
camera_pose_hold_log=""

cleanup() {
  # 이 스크립트가 직접 띄운 경우에만 죽인다 — 이미 떠 있던 걸 우리가 죽이면 다른
  # 세션(예: 검출기 캘리브레이션)을 방해한다. exec 로 bag record 에 프로세스 이미지를
  # 넘기면 트랩이 못 걸리므로 아래에서 exec 를 쓰지 않는다.
  if [[ -n "$camera_pose_hold_pid" ]]; then
    kill "$camera_pose_hold_pid" 2>/dev/null || true
    wait "$camera_pose_hold_pid" 2>/dev/null || true
  fi
}
trap cleanup EXIT

# 필수 — 우리는 항상 15도 아래로 내려서 쓴다. 건너뛰는 옵션은 두지 않는다.
if ! grep -qx "/camera_pose_hold/locked" <<<"$TOPIC_LIST"; then
  echo "camera_pose_hold 미실행 — 자동 실행 (tilt 15deg 아래, config/system.yaml)..."
  camera_pose_hold_log="$(mktemp -t camera_pose_hold.XXXXXX.log)"
  ros2 run amet_perception camera_pose_hold \
    --ros-args --params-file "$REPO_ROOT/config/system.yaml" \
    >"$camera_pose_hold_log" 2>&1 &
  camera_pose_hold_pid=$!

  waited=0
  until ros2 topic list 2>/dev/null | grep -qx "/camera_pose_hold/locked"; do
    if ! kill -0 "$camera_pose_hold_pid" 2>/dev/null; then
      die "camera_pose_hold 가 바로 죽었다. 로그: $camera_pose_hold_log"
    fi
    sleep 0.5
    waited=$((waited + 1))
    if (( waited >= 20 )); then
      die "camera_pose_hold 를 10초 안에 띄우지 못했다. 로그: $camera_pose_hold_log"
    fi
  done
  TOPIC_LIST="$(ros2 topic list 2>/dev/null || true)"
fi

echo "카메라 자세 정합 확인 중..."
LOCKED="$(timeout 15 ros2 topic echo /camera_pose_hold/locked std_msgs/msg/Bool \
            --once --field data 2>/dev/null || true)"
if grep -qiw 'true' <<<"$LOCKED"; then
  echo "  정합 확인."
elif grep -qiw 'false' <<<"$LOCKED"; then
  die "카메라 자세가 목표에서 벗어나 있다. camera_pose_hold 로그: ${camera_pose_hold_log:-(기존 실행 중인 노드)}"
else
  die "/camera_pose_hold/locked 를 읽지 못했다. 받은 출력: '${LOCKED}'
  로그: ${camera_pose_hold_log:-(기존 실행 중인 노드)}"
fi

# `-a` 로 전부 받으니 검출기 출력이 녹화 목록에서 빠지는 실수 자체가 성립하지 않는다 —
# 떠 있는 노드의 토픽은 EXCLUDE 에 없는 한 자동으로 잡힌다.

mkdir -p "$SESSION"

git_sha="$(git -C "$REPO_ROOT" rev-parse --short HEAD 2>/dev/null || echo unknown)"
# `git status | head -c1` 은 head 가 파이프를 먼저 닫아 git 이 SIGPIPE 로 죽는다.
# set -o pipefail 이 그걸 실패로 보고 set -e 가 스크립트를 조용히 끝낸다 —
# **녹화가 시작조차 안 된다.** 실차에서 실제로 그렇게 죽는 것을 확인했다.
git_dirty="$(git -C "$REPO_ROOT" status --porcelain 2>/dev/null || true)"
# `[[ ... ]] && ...` 를 그냥 쓰면 조건이 거짓일 때 **줄 전체가 거짓을 반환**하고
# set -e 가 스크립트를 조용히 끝낸다 — 작업트리가 깨끗하면 녹화가 시작조차 안 된다.
# (대회 당일 커밋 직후가 정확히 그 상황이다.) if 로 쓰면 그 함정이 없다.
if [[ -n "$git_dirty" ]]; then
  git_sha="${git_sha}-dirty"
fi

tilt_raw="$(timeout 5 ros2 param get /camera_pose_hold tilt_down_deg 2>/dev/null || echo '')"

# JSON 조립은 vehicle_session_meta.py 에 맡긴다 — ros2 param get 출력 형식이 배포판마다
# 달라 셸에서 조립하면 깨진 JSON 이 조용히 만들어진다(session_meta.py 의 이유와 같다).
STAMP="$STAMP" GIT_SHA="$git_sha" HOSTNAME_="$(hostname)" \
TILT_RAW="$tilt_raw" LOCATION="${LOCATION:-}" \
SCENARIO="${SCENARIO:-}" NOTES="${NOTES:-}" \
  python3 "$(dirname "${BASH_SOURCE[0]}")/vehicle_session_meta.py" "$SESSION/meta.json"

read_meta() {
  python3 -c 'import json,sys;v=json.load(open(sys.argv[1])).get(sys.argv[2]);print("" if v is None else v)' \
    "$SESSION/meta.json" "$1" 2>/dev/null || echo ''
}
tilt_deg="$(read_meta camera_tilt_down_deg)"

# -a 라 녹화 도중 새로 뜨는 토픽까지 계속 잡힌다 — 그래서 시작 시점 목록은 "이 세션에
# 실제로 기록된 전부"가 아니라 참고용 스냅샷이다(EXCLUDE 는 이미 뺀 상태로 적는다).
recorded_snapshot=()
# 토픽 이름엔 공백이 없다. 줄바꿈으로 구분된 목록을 단어로 쪼갠다.
# (지시문 줄에는 설명을 붙일 수 없다 — shellcheck 가 key=value 로만 읽는다.)
# shellcheck disable=SC2086
for t in $TOPIC_LIST; do
  excluded=0
  for x in "${EXCLUDE_TOPICS_ARR[@]}"; do [[ "$t" == "$x" ]] && excluded=1; done
  (( excluded )) || recorded_snapshot+=("$t")
done
printf '%s\n' "${recorded_snapshot[@]}" > "$SESSION/topics.txt"

echo
echo "SESSION : $SESSION"
echo "tilt    : ${tilt_deg} deg 아래"
echo "topics  : 전체(-a) 중 제외 ${#EXCLUDE_TOPICS_ARR[@]}개 — 시작 시점 스냅샷 ${#recorded_snapshot[@]}개, 이후 새 토픽도 계속 잡힘"
echo "제외    : ${EXCLUDE_TOPICS_ARR[*]}"
echo
echo "재생   : ros2 bag play ${SESSION}/bag"
echo "종료   : Ctrl+C"
echo

# exec 를 쓰지 않는다 — 그러면 이 프로세스가 통째로 bag record 로 치환돼 위 cleanup
# 트랩(camera_pose_hold 종료)이 못 걸린다. Ctrl+C 는 foreground 프로세스 그룹 전체에
# 가니 bag record 도 정상적으로 함께 멈춘다.
ros2 bag record -a -o "$SESSION/bag" --exclude-topics "${EXCLUDE_TOPICS_ARR[@]}"
