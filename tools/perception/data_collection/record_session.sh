#!/usr/bin/env bash
# 자동 라벨 생성을 위한 수집 세션. 카메라 + 카메라 각도 + 차량/물체 정답을 한 bag 에 묶는다.
#
#   source /opt/ros/jazzy/setup.bash && source install/setup.bash
#   ./tools/perception/data_collection/record_session.sh
#
# 사전에 두 노드가 떠 있어야 한다.
#   ros2 run amet_perception camera_pose_hold      --ros-args --params-file config/system.yaml
#   ros2 run amet_perception sim_truth_publisher   --ros-args --params-file config/system.yaml
#
# 환경변수
#   AMET_SESSION_ROOT   세션 저장 루트 (기본 <레포>/data/sessions — data/README.md 참고)
#   SCENARIO            시나리오 메모 (예: "콘 6개 예선배치, 시계방향 1랩")
#   NOTES               자유 메모
#   TAG                 세션 폴더명에 덧붙일 짧은 태그 (예: brightness_1.0)
#   EXCLUDE_TOPICS      추가로 뺄 토픽 (공백 구분). 기본 제외 목록에 덧붙는다.
#                       예: EXCLUDE_TOPICS="/camera/camera_info /diagnostics"
#   SKIP_LOCK_CHECK=1      카메라 자세 확인 건너뛰기 (권장하지 않음)
#   SKIP_LIGHT_CHECK=1     신호등 정답·카메라 불일치를 무시하고 진행
#   SKIP_CLOCK_CHECK=1     카메라·정답 시계 불일치를 무시하고 진행
#
# 토픽은 화이트리스트가 아니라 `ros2 bag record -a`(전체 토픽)로 받는다 — 인지 쪽에서
# 토픽 이름을 바꾸거나 새 디버그 토픽을 추가할 때마다 이 스크립트를 고쳐야 했던 걸 없앤다.
# 녹화 도중 새로 뜨는 토픽도 계속 잡힌다(rosbag2 기본 discovery). 빼는 건 원본 대비
# 불필요하게 커지는 것만이다(아래 EXCLUDE 목록). 같은 방식을 실차 쪽에도 쓴다 —
# tools/perception/vehicle_logging/record_vehicle_session.sh.
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
# 데이터 실체는 레포 안 data/ 로 모은다(.gitignore 제외 대상). 규칙은 data/README.md.
ROOT="${AMET_SESSION_ROOT:-$REPO_ROOT/data/sessions}"
STAMP="$(date +%Y%m%d_%H%M%S)"
STAMP="${STAMP}${TAG:+_${TAG}}"
SESSION="${ROOT}/${STAMP}"

# 기본으로 제외하는 토픽 — 전부 받되 명백히 불필요한 것만 뺀다.
#   /camera/image_raw   compressed 본이 따로 있다. raw 까지 받으면 용량만 두 배다.
#   /rosout             사람이 읽는 로그 텍스트. 분석에 안 쓴다.
#   /parameter_events   파라미터 변경 이벤트. 분석에 안 쓴다.
EXCLUDE_TOPICS_ARR=(
  /camera/image_raw
  /rosout
  /parameter_events
)
if [[ -n "${EXCLUDE_TOPICS:-}" ]]; then
  # shellcheck disable=SC2206
  EXCLUDE_TOPICS_ARR+=(${EXCLUDE_TOPICS})
fi

# 이게 없으면 라벨을 만들 수 없다. 없으면 녹화 자체를 거부한다.
REQUIRED=(
  /camera/image_raw/compressed
  /joint_states
  /sim_truth_publisher/vehicle_pose
  /sim_truth_publisher/objects
  # 신호등 색(적/녹)은 /objects 에 없고 이 토픽에만 있다. 없이 녹화하면 신호등 색
  # 라벨을 영원히 만들 수 없다(2026-08-21 수집분이 그랬다) — 그래서 필수로 둔다.
  # 이 토픽이 없다고 나오면 sim_truth_publisher 를 새로 띄운다(코드가 최신인지 확인).
  /sim_truth_publisher/traffic_lights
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
  echo "camera_pose_hold / sim_truth_publisher 가 떠 있는지 확인." >&2
  exit 1
fi

# 카메라 각도가 틀어진 채 모으면 라벨이 전부 어긋난다. 각도 정합을 확인하고 시작한다.
if [[ "${SKIP_LOCK_CHECK:-0}" != "1" ]]; then
  echo "카메라 자세 정합 확인 중..."
  # [미검증 U1 — docs/perception-s2-runbook.md §4] ros2 topic echo 의 출력 형식은
  # 배포판마다 다르다(True / true / "data: true" / '---' 구분자 동반).
  # 정확한 형태를 가정하지 않고 참/거짓 토큰의 존재만 본다.
  LOCKED="$(timeout 10 ros2 topic echo /camera_pose_hold/locked std_msgs/msg/Bool \
              --once --field data 2>/dev/null || true)"
  if grep -qiw 'true' <<<"$LOCKED"; then
    echo "  정합 확인."
  elif grep -qiw 'false' <<<"$LOCKED"; then
    die "카메라 자세가 목표에서 벗어나 있다. camera_pose_hold 로그를 확인."
  else
    die "/camera_pose_hold/locked 를 읽지 못했다. 받은 출력: '${LOCKED}'
  camera_pose_hold 가 떠 있는지 확인하고, 그래도 안 되면 이 출력을 팀에 공유해 주세요
  (ros2 topic echo --field 의 출력 형식이 배포판마다 달라 파싱을 맞춰야 할 수 있습니다).
  임시로 넘어가려면 SKIP_LOCK_CHECK=1."
  fi
fi

# `-a` 로 전부 받으니 검출기가 떠 있는데 그 출력이 녹화 목록에서 빠지는 실수 자체가
# 성립하지 않는다(2026-08-24 에 EXTRA_TOPICS 를 export 한 셸이 아닌 곳에서 실행해 세션
# 3개를 검출기 토픽 없이 녹화한 적이 있다) — 떠 있는 노드의 토픽은 EXCLUDE 에 없는 한
# 자동으로 잡힌다.

# 신호등 정답과 카메라가 본 색이 어긋난 채 녹화되는 것을 막는다.
# 시뮬은 색 변경을 '램프색이 구워진 모델 remove+create' 로 하는데, gz **센서** 렌더 씬이
# 그 교체를 반영하지 못한다 — 웹 뷰어는 바뀌는데 /camera/image_raw 는 안 바뀐다
# (2026-08-24 실측: 점등 GREEN 550px 고정, API 는 red/green/red). 상태는 먼저 커밋되고
# 롤백되지 않으므로(sim_api.py _set_light_target / _finish_yellow) 정답 쪽이 틀린 값이 된다.
# 검출기가 확신을 갖고 다른 색을 볼 때만 막는다 — 멀어서 UNKNOWN 인 것은 정상이다.
if [[ "${SKIP_LIGHT_CHECK:-0}" != "1" ]] && grep -qx "/amet_detector/traffic_diag" <<<"$TOPIC_LIST"; then
  echo "신호등 정답·카메라 대조 중..."
  DIAG="$(timeout 10 ros2 topic echo /amet_detector/traffic_diag --once --full-length 2>/dev/null || true)"
  TRUTH="$(timeout 10 ros2 topic echo /sim_truth_publisher/traffic_lights --once --full-length 2>/dev/null || true)"
  VERDICT="$(python3 "$(dirname "${BASH_SOURCE[0]}")/light_consistency.py" "$DIAG" "$TRUTH" 2>/dev/null || echo "skip 대조 스크립트 실행 실패")"
  case "$VERDICT" in
    ok*)   echo "  ${VERDICT#ok }" ;;
    skip*) echo "  건너뜀 — ${VERDICT#skip }" ;;
    *)     die "신호등 정답이 카메라와 다르다: ${VERDICT#fail }
  시뮬 쪽 문제다. 정답 쪽이 틀린 값이므로 이대로 녹화하면 거짓 GO 판정이 오탐한다.
  카메라가 보고 있는 색을 POST 해서 정답을 맞춘 뒤 녹화하세요:
    curl -X POST -H 'Content-Type: application/json' -d '{\"state\":\"green\"}' \\
      http://localhost/sim/api/traffic_lights/light1
  배경과 대응은 docs/perception-s2-runbook.md §10.
  콘·도로 장면만 녹화할 것이면 SKIP_LIGHT_CHECK=1."
      ;;
  esac
fi

# 카메라와 정답 pose 가 같은 시계인지 본다. check_bag.py 가 같은 것을 보지만 녹화 후다.
# 2026-08-24 에 정답 노드를 --params-file 없이 띄워 use_sim_time 이 false 로 돌았고,
# 카메라는 시뮬 시계·정답은 시스템 시계로 찍혀 130초 세션이 통째로 못 쓰게 됐다.
if [[ "${SKIP_CLOCK_CHECK:-0}" != "1" ]]; then
  echo "카메라·정답 시계 대조 중..."
  CLOCK="$(python3 "$(dirname "${BASH_SOURCE[0]}")/clock_check.py" 2>/dev/null || echo "skip 시계 확인 실행 실패")"
  case "$CLOCK" in
    ok*)   echo "  ${CLOCK#ok }" ;;
    skip*) echo "  건너뜀 — ${CLOCK#skip }" ;;
    *)     die "카메라와 정답 pose 가 다른 시계를 쓴다: ${CLOCK#fail }
  정답 노드를 파라미터 파일과 함께 다시 띄우세요 (use_sim_time: true 가 거기 있습니다):

    ros2 run amet_perception sim_truth_publisher --ros-args --params-file config/system.yaml

  이대로 녹화하면 자동 라벨도 validate_sim.py 의 pose 매칭(60ms 허용)도 전부 실패합니다.
  넘기려면 SKIP_CLOCK_CHECK=1."
      ;;
  esac
fi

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

# 어떤 월드인지 bag 밖에서도 바로 보이게 남긴다. 연습 월드와 대회 월드를 섞으면
# 트랙 길이·도로폭·콘 크기가 달라서 라벨이 무의미해진다.
world_raw="$(timeout 5 ros2 topic echo /sim_truth_publisher/world std_msgs/msg/String \
               --once --field data 2>/dev/null || echo '')"

tilt_raw="$(timeout 5 ros2 param get /camera_pose_hold tilt_down_deg 2>/dev/null || echo '')"

# JSON 조립은 session_meta.py 에 맡긴다. ros2 topic echo / param get 의 출력 형식이
# 배포판마다 달라서(값만 / 'data:' 접두 / '---' 구분자 / 따옴표 이스케이프) 셸에서
# 조립하면 깨진 JSON 이 조용히 만들어진다. 그쪽은 단위 테스트로 형식 변형을 커버한다.
STAMP="$STAMP" GIT_SHA="$git_sha" HOSTNAME_="$(hostname)" \
WORLD_RAW="$world_raw" TILT_RAW="$tilt_raw" \
SCENARIO="${SCENARIO:-}" NOTES="${NOTES:-}" \
  python3 "$(dirname "${BASH_SOURCE[0]}")/session_meta.py" "$SESSION/meta.json"

read_meta() {
  python3 -c 'import json,sys;v=json.load(open(sys.argv[1])).get(sys.argv[2]);print("" if v is None else v)' \
    "$SESSION/meta.json" "$1" 2>/dev/null || echo ''
}
world_json="$(read_meta world)"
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
echo "world   : ${world_json:-(조회 실패)}"
echo "tilt    : ${tilt_deg} deg 아래"
echo "topics  : 전체(-a) 중 제외 ${#EXCLUDE_TOPICS_ARR[@]}개 — 시작 시점 스냅샷 ${#recorded_snapshot[@]}개, 이후 새 토픽도 계속 잡힘"
echo "제외    : ${EXCLUDE_TOPICS_ARR[*]}"
echo
echo "재생   : ros2 bag play ${SESSION}/bag --clock"
echo "종료   : Ctrl+C"
echo

exec ros2 bag record -a -o "$SESSION/bag" --exclude-topics "${EXCLUDE_TOPICS_ARR[@]}"
