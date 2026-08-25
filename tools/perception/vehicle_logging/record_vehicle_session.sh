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
#   EXTRA_TOPICS          추가로 녹화할 토픽 (공백 구분). 인지/제어 노드 출력까지 같이 담을 때 쓴다.
#                         예: EXTRA_TOPICS="/amet/perception/state /amet_detector/debug/compressed /cmd_vel"
#   SKIP_DETECTOR_CHECK=1  검출기 출력이 녹화 목록에 없어도 진행
#
# 카메라 자세(15deg 아래) 확인은 건너뛸 수 없다 — 항상 이 각도로 쓰기로 했으므로
# camera_pose_hold 가 없으면 이 스크립트가 자동으로 띄우고 정합을 확인한다.
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
# 데이터 실체는 레포 안 data/ 로 모은다(.gitignore 제외 대상). 규칙은 data/README.md.
ROOT="${AMET_SESSION_ROOT:-$REPO_ROOT/data/sessions}"
STAMP="$(date +%Y%m%d_%H%M%S)"
STAMP="${STAMP}${TAG:+_${TAG}}"
SESSION="${ROOT}/${STAMP}"

# docs/interfaces.md §Official inputs — 실차가 실제로 쏘는 공식 토픽. /clock 은 없다
# (실차는 use_sim_time=false, 시스템 시계를 쓴다 — sim 재생용 /clock 이 아예 없다).
TOPICS=(
  /camera/image_raw/compressed
  /joint_states
  /camera/tilt
  /camera/pan
  /scan
  /scan_filtered
  /odom
  /odom/laser
  /imu
  /battery_state
  /camera_pose_hold/locked
)

# 여기부터는 "공식 입력"이 아니라 실차 드라이버/텔레옵이 내는 제어·상태 토픽이다.
# 2026-08-25 트랙 연습주행처럼 camera_pose_hold 없이 키보드로 순수 주행만 하는
# 세션에서는 이 토픽들이 곧 정답 궤적/조향 이력이다 — 없으면 나중에 제어 튜닝을
# 재현할 방법이 없다. sim 에는 이 이름들이 없다(실차: /physicar_driver, /joy_node,
# /physicar_joy_teleop — `ros2 node list` 로 확인, 2026-08-25).
TOPICS+=(
  /cmd_vel
  /speed
  /steering
  /teleop/speed
  /teleop/steering
  /teleop/status
  /joy
  /physicar_driver/calibration_status
  /physicar_joy_teleop/status
  /tf
  /tf_static
)

# 인지/제어 결과까지 같은 bag 에 담고 싶을 때 쓴다. 없는 토픽은 rosbag2 가 기다리기만
# 하므로 무해하지만, 필수 목록에는 넣지 않는다 — 노드가 안 떠 있어도 원본 수집은 돼야 한다.
if [[ -n "${EXTRA_TOPICS:-}" ]]; then
  # shellcheck disable=SC2206
  TOPICS+=(${EXTRA_TOPICS})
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

# 검출기가 떠 있는데 그 출력이 녹화 목록에 없으면 막는다 — 나중에 EXTRA_TOPICS 를 export 한
# 셸이 아닌 곳에서 실행하는 실수는 사람이 알아채기 어렵다(sim 수집에서 실제로 있었던 일).
if [[ "${SKIP_DETECTOR_CHECK:-0}" != "1" ]] && grep -qx "/amet/perception/state" <<<"$TOPIC_LIST"; then
  in_list=0
  for t in "${TOPICS[@]}"; do [[ "$t" == "/amet/perception/state" ]] && in_list=1; done
  if (( ! in_list )); then
    die "검출기가 떠 있는데 그 출력이 녹화 목록에 없다.
  EXTRA_TOPICS 를 녹화 명령과 같은 줄에 주세요 (export 는 셸을 옮기면 날아갑니다).
  검출기 출력 없이 원본만 모을 것이면 SKIP_DETECTOR_CHECK=1."
  fi
fi

mkdir -p "$SESSION"

git_sha="$(git -C "$REPO_ROOT" rev-parse --short HEAD 2>/dev/null || echo unknown)"
git_dirty="$(git -C "$REPO_ROOT" status --porcelain 2>/dev/null | head -c1)"
[[ -n "$git_dirty" ]] && git_sha="${git_sha}-dirty"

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

printf '%s\n' "${TOPICS[@]}" > "$SESSION/topics.txt"

echo
echo "SESSION : $SESSION"
echo "tilt    : ${tilt_deg} deg 아래"
echo "topics  : ${#TOPICS[@]}개"
echo
echo "재생   : ros2 bag play ${SESSION}/bag"
echo "종료   : Ctrl+C"
echo

# 목록에 없는 토픽은 조용히 빠진다. 있는 것만 기록한다.
present=()
for t in "${TOPICS[@]}"; do
  if grep -qx "$t" <<<"$TOPIC_LIST"; then
    present+=("$t")
  else
    echo "  건너뜀 (미발행): $t"
  fi
done

# exec 를 쓰지 않는다 — 그러면 이 프로세스가 통째로 bag record 로 치환돼 위 cleanup
# 트랩(camera_pose_hold 종료)이 못 걸린다. Ctrl+C 는 foreground 프로세스 그룹 전체에
# 가니 bag record 도 정상적으로 함께 멈춘다.
ros2 bag record -o "$SESSION/bag" "${present[@]}"
