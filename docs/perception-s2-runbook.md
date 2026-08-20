# S2 수집 파이프라인 실증 runbook

> **대상:** 시뮬레이터(Codespaces)에서 이 파이프라인을 처음 돌려보는 사람 또는 Claude.
> **목적:** S3(자동 라벨 생성)로 넘어가기 전에, 수집된 bag 이 라벨을 만들 수 있는 상태인지 확인.
>
> 구현 배경은 [perception-primer.md](./perception-primer.md), 절차는
> [perception-workflow.md](./perception-workflow.md#수집-세션-s2) 를 본다.

## 왜 runbook 이 필요한가

이 파이프라인에는 **개발 환경에서 검증할 수 없었던 가정**이 몇 개 있다. ROS 2 와 시뮬레이터가
없는 곳에서 만들었기 때문이다. 단위 테스트로 커버한 부분은 커버했지만, 실제 출력 형식과
성능은 시뮬에서만 확인된다.

**§4 의 미검증 가정을 먼저 읽고, 각 항목의 확인 명령을 실행해 결과를 기록해 주세요.**
가정이 깨지면 그 자리에서 고쳐야 S3 가 사상누각이 되지 않는다.

## 0. 자동 점검 (먼저 이걸 돌리세요)

§2 의 노드 둘을 띄운 뒤 아래 한 줄이면 U1~U4 를 전부 점검한다. 읽기만 하고 아무것도 바꾸지 않는다.

```bash
./tools/perception/data_collection/verify_s2.sh
```

출력에 `[실패]` 가 있으면 §4 에서 해당 항목을 찾아 조치한다. **출력 전체를 그대로 공유**하면
`ros2 topic echo` 의 실제 형식과 실측 Hz 가 같이 담기므로 §5 를 따로 채우지 않아도 된다.

아래 §1~§3 은 수동으로 하나씩 확인하고 싶을 때 본다.

## 1. 사전 조건

```bash
cd ~/physicar_ws/2026-AMET
git pull --rebase
colcon build --symlink-install && source install/setup.bash
```

시뮬레이터가 **대회 월드**로 떠 있어야 한다.

```bash
curl -s http://localhost/sim/api/world | python3 -m json.tool | head -6
```

`"world_id": "71e69ee938032295503bfed557fde18c"`, `"display": "AMET 2026"` 이어야 한다.
`e09090b0...` 이면 연습 월드다 — 트랙 길이·도로폭·콘 크기가 달라 라벨이 무의미해진다.

## 2. 실행

터미널 셋을 쓴다.

```bash
# 터미널 1 — 카메라 각도 고정
ros2 run amet_perception camera_pose_hold --ros-args --params-file config/sim/system.yaml

# 터미널 2 — 시뮬 정답 재발행
ros2 run amet_perception sim_truth_publisher --ros-args --params-file config/sim/system.yaml

# 터미널 3 — 녹화 (30초면 충분하다)
SCENARIO="실증 테스트, 정지 상태" ./tools/perception/data_collection/record_session.sh
```

## 3. 통과 기준

### 3.1 카메라 각도 (터미널 1)

```
카메라 자세 정합 — tilt: 관측 -14.83deg 목표 -15.00deg, pan: ... 수집·추론 가능.
```

`정합` 이 안 뜨면 녹화가 거부된다. 각도가 틀어진 채 모은 데이터는 라벨이 전부 어긋나므로
이건 의도된 동작이다.

### 3.2 정답 재발행 (터미널 2)

```
시뮬 정답 재발행 시작: http://localhost/sim/api (use_sim_time=True). ...
월드: AMET 2026 (world_id 71e69ee9..., evaluation True)
물체 구성: light 1, object 6, wall 4
폴링률 — vehicle 19.4/20Hz (지연 12ms, 실패 0) | objects 5.0/5Hz (지연 9ms, 실패 0)
```

- `물체 구성` 이 **light 1, object 6, wall 4** 여야 한다
- `폴링률` 에 `목표 미달` 표시가 없어야 한다

### 3.3 녹화 (터미널 3)

```
SESSION : /home/physicar/amet_sessions/20260820_...
world   : {'world_id': '71e69ee9...', ...}
tilt    : 15.0 deg 아래
topics  : 12개
```

`world` 가 비어 있거나 `{'raw': ...}` 면 **§4 U1 이 깨진 것**이다 — 그 출력을 그대로 보고해 주세요.

### 3.4 결과 검사

Ctrl+C 로 녹화를 끝낸 뒤:

```bash
SESSION=$(ls -td ~/amet_sessions/*/ | head -1)
cat "$SESSION/meta.json"
ros2 bag info "$SESSION/bag"
```

`meta.json` 확인:

- [ ] `world.world_id` 가 `71e69ee938032295503bfed557fde18c`
- [ ] `camera_tilt_down_deg` 가 숫자 (문자열이나 null 이 아님)

`bag info` 확인 — 아래 넷이 **모두 0 이 아닌 개수**여야 한다. 하나라도 0 이면 라벨을 만들 수 없다.

- [ ] `/camera/image_raw/compressed`
- [ ] `/joint_states`
- [ ] `/sim_truth_publisher/vehicle_pose`
- [ ] `/sim_truth_publisher/objects`

### 3.5 시간 정합 (가장 중요)

카메라 프레임과 pose 가 **같은 시계**로 stamp 돼야 짝지을 수 있다.

```bash
python3 tools/perception/data_collection/check_bag.py "$SESSION/bag"
```

## 4. 미검증 가정

개발 환경에 ROS 2 와 시뮬레이터가 없어 확인하지 못한 것들이다. **각 항목을 확인하고 결과를
기록해 주세요.**

### U1 — `ros2 topic echo --field data` 의 출력 형식

`record_session.sh` 가 `world` 와 `locked` 를 이 명령으로 읽는다. 출력 형식이 배포판마다
달라서 [`session_meta.py`](../tools/perception/data_collection/session_meta.py) 에서
값만 / `data:` 접두 / `---` 구분자 / 따옴표 이스케이프 네 변형을 모두 받도록 했고
단위 테스트 17개로 커버했다. **하지만 Jazzy 의 실제 출력은 보지 못했다.**

```bash
echo "--- world ---"
ros2 topic echo /sim_truth_publisher/world std_msgs/msg/String --once --field data | cat -A | head -5
echo "--- locked ---"
ros2 topic echo /camera_pose_hold/locked std_msgs/msg/Bool --once --field data | cat -A | head -5
```

`cat -A` 로 보이지 않는 문자까지 확인한다. **이 출력을 그대로 기록해 주세요.**
`meta.json` 의 `world` 가 정상이면 통과다.

### U2 — 20 Hz HTTP 폴링이 유지되는가

`/sim/api/pose` 를 20 Hz 로 부르는데, 4 vCPU 클라우드 머신에서 유지될지 모른다.
못 따라가면 프레임과 pose 사이 시간 간격이 벌어져 라벨 위치가 밀린다.

터미널 2 의 `폴링률` 로그를 10 초 이상 관찰한다.

| 관찰 | 조치 |
|---|---|
| `vehicle 19~20/20Hz` | 통과 |
| `목표 미달` 이 계속 뜸 | `vehicle_rate_hz` 를 10 으로 낮추고 재측정 |
| `지연` 이 50ms 초과 | `request_timeout_sec` 를 늘리고, rate 를 낮춤 |
| `실패` 가 계속 증가 | API 주소·시뮬 상태 확인 |

**관찰된 실측 Hz 와 지연을 기록해 주세요.** S3 의 보간 방식이 여기에 달려 있다.

### U3 — 카메라와 pose 의 시계가 같은가

카메라 프레임은 gz 브리지가 **시뮬 시간**으로 stamp 한다. `sim_truth_publisher` 는
`use_sim_time: true` 로 맞춰 뒀지만 실제로 정렬되는지는 확인해야 한다.

`check_bag.py` 의 `시계 정합` 항목이 이걸 본다. 두 토픽의 stamp 범위가 겹치지 않으면
**서로 다른 시계**를 쓰는 것이고, 그러면 S3 를 시작할 수 없다.

### U4 — `/clock` 이 실제로 발행되는가

`use_sim_time: true` 인데 `/clock` 이 안 오면 노드가 pose 발행을 보류하고 경고를 낸다
(0 으로 stamp 된 데이터가 쌓이는 것보다 낫다).

```bash
ros2 topic hz /clock
```

터미널 2 에 `시계가 아직 0 이다` 경고가 계속 뜨면 `use_sim_time: false` 로 바꿔 재시도하고,
그 경우 U3 를 반드시 다시 확인한다.

## 5. 결과 보고

아래를 채워서 공유해 주세요. S3 설계가 이 값들에 직접 의존합니다.

```text
U1  world echo 출력:      (cat -A 결과 그대로)
    locked echo 출력:     (cat -A 결과 그대로)
    meta.json world:      정상 / 깨짐
U2  vehicle 실측:         __._ Hz, 지연 __ ms, 실패 __
    objects 실측:         __._ Hz
U3  시계 정합:            통과 / 실패
U4  /clock:               __._ Hz / 없음
bag 토픽별 메시지 수:      (ros2 bag info 결과)
막힌 지점:                 (있으면 로그 그대로)
```
