# 실차 연습 세션 명령어 (2026-08-26)

## 대회 본주행 — run.sh 한 줄

규정은 `run.sh` 를 **source** 해서 팀 코드를 실행한다. 동작은 환경변수로 고른다.

```bash
AMET_ENABLE_MOTION=true source ./run.sh
```

`AMET_START_TIMEOUT` 기본은 **40초** — 그 안에 초록이 오면 그때, 안 오면 신호등
인식 실패로 판단하고 40초 뒤 그냥 출발한다(빨간불 출발 10초 페널티보다 그 자리에
멈춰 있는 게 더 나쁘다는 판단). 초록만 기다리게 하려면 `AMET_START_TIMEOUT=-1`
을 명시적으로 준다.

| 환경변수 | 기본 | 뜻 |
|---|---|---|
| `AMET_PROFILE` | vehicle | `sim` 이면 시뮬레이터도 같이 띄운다 |
| `AMET_ENABLE_MOTION` | **true** | 정지 시험은 `false`를 명시한다 |
| `AMET_ROAD_SOURCE` | sem | 학습 기반 인지 |
| `AMET_TRAFFIC_LIGHT` | wontae | `off` 면 신호등 노드를 안 띄움. `roi` 는 08-26 실차에서 안 돼서 기본에서 뺐다 |
| `AMET_START_TIMEOUT` | (config 40) | `-1` 초록까지 무한정 / `0` 즉시 / `40` 40 초 뒤 자동(기본) |
| `AMET_ROI_PRESET` | current | 신호등 창. 안 잡히면 `wide` |
| `AMET_CRUISE_SPEED` / `AMET_MAXIMUM_SPEED` / `AMET_MINIMUM_SPEED` | (config) | 속도 |
| `AMET_ENABLE_AVOIDANCE` | (config true) | `false` 면 항상 중앙 |
| `AMET_EXTRA` | | 런치에 그대로 붙일 인자 (`"corner_inside_deg:=0"`) |

`source` 로 불러도 **셸이 닫히지 않는다.** 예전 판은 끝에서 `exit` 를 불러
운영자의 터미널을 통째로 닫았다.


실차는 `merge_logic` 상태다. 내 스택을 시험하려면 **브랜치를 바꿔 빌드**해야 한다.
아래 순서를 위에서부터 따른다 — 앞이 안 되면 뒤는 의미가 없다.

## 0. 브랜치 전환과 빌드

```bash
cd ~/2026-AMET
git stash -u                      # merge_logic 쪽 미커밋이 있으면 보관
git fetch origin --prune
git checkout race_yuntae && git pull --rebase origin race_yuntae
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

빌드가 `OpenCVConfig.cmake 를 못 찾는다` 로 죽으면 **컨테이너 이미지가 낡은
것**이다. `libopencv-dev` 는 `docker/Dockerfile.ml` 에 이미 있으므로 이미지를
다시 만들면 된다. 패키지를 건너뛰지 말 것 — 건너뛰면 그 패키지의 테스트도
같이 사라져서 로컬 검증이 조용히 얕아진다.

`amet_msgs` 가 `rosidl_typesupport_c 를 import 할 수 없다` 로 죽으면 **빌드
디렉터리가 섞인 것**이다(`--symlink-install` 과 일반 빌드를 오갔을 때).
`rm -rf build install log` 후 다시 빌드하면 낫는다.

**돌아갈 때**는 `git checkout merge_logic && colcon build --symlink-install` 이다.

## 1. 녹화는 항상 같이 돈다

```bash
./tools/perception/vehicle_logging/record_vehicle_session.sh <세션이름>
```

주행 런치와 **같이 띄워도 카메라 정합이 충돌하지 않는다.** 두 발행자가
`/camera/tilt` 에 같은 값을 보낸다는 것을 실측으로 확인했다 — `bev_node` 의
`radians(-15.0)` 과 `camera_pose_hold` 의 `command_for_down_deg(15.0)` 이 모두
`-0.261799 rad` 이고, 동시 실행 중 12 초 관찰에서 관측된 값은 그 하나뿐이었다.

녹화 스크립트는 `/camera_pose_hold/locked` 가 없을 때만 `camera_pose_hold` 를
띄운다. `road_source:=sem` 으로 주행하면 런치가 이미 띄우므로 스크립트는 건너뛴다.

## 2. 우선순위 — 이 순서로 올린다

각 단계가 **되는 것을 확인한 다음** 다음으로 간다. 한 번에 여러 개를 바꾸면
안 될 때 무엇 때문인지 알 수 없다.

### T1. 인지만 — 움직이지 않고 본다

```bash
ros2 launch amet_bringup amet.launch.py profile:=vehicle \
  road_source:=sem enable_motion:=false
```

`rqt_image_view` 나 `ros2 topic echo /amet/perception/planning_lane --field valid`
로 다섯 경로가 나오는지 본다. **모터는 돌지 않는다.**

볼 것: `valid` 가 90% 넘게 true 인가. 코너에서 경로가 끊기지 않는가.

### T2. 주행만 — 신호등도 회피도 끄고

```bash
ros2 launch amet_bringup amet.launch.py profile:=vehicle \
  road_source:=sem enable_motion:=true \
  traffic_light_source:=off start_timeout_sec:=0 \
  enable_avoidance:=false cruise_speed_mps:=0.20
```

**속도를 낮춰서 시작한다.** 차선 추종 자체가 되는지만 본다. 콘은 치우거나
피하지 않는 것을 전제로 놓는다.

볼 것: 도로 중앙을 따라가는가. 좌우로 떨지 않는가.

### T3. 회피 추가

```bash
ros2 launch amet_bringup amet.launch.py profile:=vehicle \
  road_source:=sem enable_motion:=true \
  traffic_light_source:=off start_timeout_sec:=0 \
  enable_avoidance:=true cruise_speed_mps:=0.20
```

콘을 도로 위에 하나 놓고 본다. 로그에 `Tracking line2` 처럼 중앙이 아닌 경로가
찍히면 회피가 작동한 것이다.

볼 것: 콘 앞에서 옆 경로로 옮겨가는가. 콘이 없을 때 다시 중앙으로 오는가.

### T4. 신호등 추가

```bash
ros2 launch amet_bringup amet.launch.py profile:=vehicle \
  road_source:=sem enable_motion:=true \
  traffic_light_source:=wontae start_timeout_sec:=5 \
  enable_avoidance:=true cruise_speed_mps:=0.20
```

5 초 안에 초록이 오면 그때, 안 오면 5 초 뒤 자동 출발한다. **신호등 인식이
실패해도 주행 시험이 멈추지 않는다.** 시간으로 열렸으면 로그에
`started on the 5.0s timeout without a GREEN latch` 가 찍힌다.

### T4b. 선 선택 손잡이 가르기

08-26 bag 에서 세 가지를 바꿨다. **하나씩 꺼서** 무엇 때문에 달라졌는지 가른다.
셋 다 0 이면 그날 실차에서 돌던 동작 그대로다.

```bash
#: 그날 실차 동작으로 되돌리기 (셋 다 끈다)
ros2 launch amet_bringup amet.launch.py profile:=vehicle road_source:=sem \
  enable_motion:=true traffic_light_source:=off start_timeout_sec:=0 \
  corner_inside_deg:=0 lane_hold_scale:=0 avoid_margin_m:=0

#: 코너 안쪽 편향만 빼기 (회피 개선만 시험)
ros2 launch amet_bringup amet.launch.py profile:=vehicle road_source:=sem \
  enable_motion:=true traffic_light_source:=off start_timeout_sec:=0 \
  corner_inside_deg:=0

#: 코너가 과하면 임계를 올린다 (20 -> 30 이면 안쪽 목표가 26.9% -> 16.9%)
  corner_inside_deg:=30
```

같은 bag(`20260826_094102`, 2347 프레임) 재생으로 잰 것:

| 설정 | 중앙 주행 | 선 전환 | 조향 포화 | 조향 반전 |
|---|---|---|---|---|
| 셋 다 off (그날 동작) | 87.6% | 93 회 | 9.0% | 1.73 Hz |
| 마진 + 경유 | 77.5% | **74 회** | 9.3% | 1.59 Hz |
| 기본값 (코너까지) | 56.7% | 116 회 | 13.3% | **1.53 Hz** |

**경유가 전환 횟수를 148 → 74 회로 반토막낸다**(마진만 켠 중간 단계가 148 회다).
코너 편향은 조향 포화를 9.3 → 13.3% 로 올리는데, 재생은 오픈루프라 안쪽 선을
탔을 때 **코너가 실제로 쉬워지는 이득은 잡히지 않고 비용만 보인다.** 그래서
실차에서 판단해야 하고, 그러라고 손잡이로 뺐다.

### T4c. 코리도 거르기와 동적 속도

```bash
#: 전부 끄기 — 08-26 실차와 같은 동작
  corridor_max_curvature:=0 corridor_memory_sec:=0 enable_speed_governor:=false

#: 코리도 거르기만 (A+B). A 는 B 없이 쓰지 말 것 — 아래 표 참고
  corridor_max_curvature:=2.022 corridor_memory_sec:=0.5 enable_speed_governor:=false

#: 동적 속도까지 (기본)
  maximum_speed_mps:=0.8      # 조절기가 쉬운 곳에서 여기까지 쓴다
```

같은 bag(`20260826_094102`) 재생:

| 설정 | 조향 포화 | 불가능 코리도 | 기억으로 메움 | 평균 속도 |
|---|---|---|---|---|
| 전부 off | 13.5% | — | 0.3% | 0.291 |
| A 만 | **14.4%** | 7.0% | 1.5% | 0.291 |
| A + B | **12.4%** | 7.0% | 5.6% | 0.292 |
| A + B + 속도 | 12.4% | 7.0% | 5.6% | **0.398** (+37%) |

**A 는 혼자 쓰면 오히려 나쁘다**(13.5 → 14.4%). 버린 프레임을 움직임 보정 없이
한 프레임 홀드하면 낡은 코리도가 나가기 때문이다. B 와 같이 켜야 12.4% 가 된다.

속도 조절기는 평균 속도를 37% 올린다. **다만 재생은 오픈루프라 그 속도에서
차가 길 위에 남는지는 알 수 없다** — `maximum_speed_mps` 를 한 단계씩 올리며
실차에서 확인할 것.

### T5. 속도 올리기

T2~T4 가 되면 속도만 올려 같은 명령을 다시 돌린다.

```bash
  cruise_speed_mps:=0.30      # 기본
  cruise_speed_mps:=0.40
  cruise_speed_mps:=0.50 minimum_speed_mps:=0.25
```

**한 번에 하나씩 올린다.** 떨기 시작하면 직전 값으로 돌아간다.

### T6. 대회 설정

```bash
ros2 launch amet_bringup amet.launch.py profile:=vehicle \
  road_source:=sem enable_motion:=true \
  traffic_light_source:=wontae
```

`start_timeout_sec` 기본은 **40초** — 그 안에 초록이 오면 그때, 안 오면 40초 뒤
자동 출발한다(빨간불 출발 10초 페널티보다 못 움직이는 게 더 나쁘다는 판단).
초록만 기다리게 하려면 `start_timeout_sec:=-1` 을 명시적으로 준다.

## 3. 옵션 한눈에

| 인자 | 기본 | 뜻 |
|---|---|---|
| `start_timeout_sec` | 40.0 | `-1` 초록까지 무한정 / `0` 즉시 / `40` 40 초 뒤 자동(기본) |
| `enable_avoidance` | true | false 면 항상 중앙, `/obstacles` 신선도도 안 봄 |
| `cruise_speed_mps` | 0.30 | 순항 속도 |
| `minimum_speed_mps` | 0.15 | 코너·곡률 감속의 하한. 0 이면 하한 없음 |
| `maximum_speed_mps` | 2.00 | 상한 |
| `corner_inside_deg` | 20.0 | 코너 안쪽 선을 노리기 시작하는 방위각. `0` 이면 항상 중앙 |
| `lane_hold_scale` | 1.0 | 경유 칸 점유 시간 배율. `0` 이면 경유 없이 곧바로 |
| `avoid_margin_m` | 0.06 | 확실히 비켜가려고 최소 여유에 얹는 값. `0` 이면 이전 동작 |
| `corridor_max_curvature` | 2.022 | 이보다 급한 코리도는 인지 오류로 버림. `0` 이면 끔 |
| `corridor_memory_sec` | 0.5 | 버린 자리를 직전 코리도로 메우는 시간. `0` 이면 한 프레임 |
| `enable_speed_governor` | true | 곡률·가시거리·도로폭·장애물로 동적 감속. `false` 면 예전 규칙 |
| `speed_preview_time_sec` | 2.0 | 보이는 거리를 몇 초로 칠지. 크면 보수적 |
| `maximum_acceleration_mps2` | 0.60 | 예전 0.25 에 명령이 27.4% 프레임 붙어 있었다 |
| `roi_preset` | current | 신호등 창. 안 잡히면 `wide` |
| `hsv_preset` | measured | 초록 HSV. `wontae` 는 원태가 손으로 딴 값 |
| `road_source` | cv | `sem` 이 이번에 시험할 학습 기반 인지 |
| `traffic_light_source` | wontae | `off` 면 신호등 노드를 안 띄움. `roi` 는 08-26 실차 실패로 기본에서 뺌 |
| `enable_motion` | true | 정지 시험은 false를 명시한다 |

빈 문자열을 주면 `config/system.yaml` 값을 그대로 쓴다.

## 4. 달리는 중에 볼 것

```bash
ros2 topic hz /cmd_vel                       # 20 Hz 나오는가
ros2 topic hz /amet/perception/planning_lane # 15 Hz 나오는가
ros2 topic echo /obstacles --field obstacles  # 회피가 뭘 보고 있나
```

제어 노드 로그의 `Tracking <소스>` 줄이 지금 어느 경로를 따르는지 말해 준다 —
`yellow` 가 도로 중앙, `line1`/`line2` 가 반 차로 옆, `left`/`right` 가 경계다.

## 5. 안 될 때

| 증상 | 먼저 볼 것 |
|---|---|
| 출발하지 않음 | 로그의 `waiting for start signal`. `start_timeout_sec:=0` 으로 신호등을 배제해 본다 |
| `-1`(초록까지 무한정)인데도 빨간불에 바로 출발 | 이전에 띄운 `traffic_light_node`/`traffic_light_roi_node`/`detector_node` 가 안 죽고 남아 `/traffic_light/green_flag` 에 지난 주행의 `true` 를 latch 해 둔 것(TRANSIENT_LOCAL 이라 새 판제가 붙자마자 그 값을 받는다). `run.sh` 는 재실행 전에 이 프로세스들도 검사해 걸리면 멈춘다 — `FORCE_RESTART=1 source ./run.sh` 로 정리하고 다시 켠다. `ros2 launch` 로 직접 띄웠다면 `pkill -f traffic_light_node` 등으로 수동 정리 |
| `obstacles missing or stale` 로 정지 | 라이다 노드가 떴는가. 급하면 `enable_avoidance:=false` |
| `lane missing or stale` 로 정지 | `road_source:=sem` 인데 모델 로딩이 끝났는가. `T1` 으로 돌아간다 |
| 좌우로 떰 | `cruise_speed_mps` 를 낮춘다. 그래도면 `enable_avoidance:=false` 로 원인을 가른다 |
| 너무 느림 | `minimum_speed_mps` 를 올린다 (감속 하한) |

## 6. 이번 세션에 꼭 남길 bag

1. **T2 주행 bag** — 새 인지·추종으로 달린 기록. 지금까지 없던 데이터다
2. **T3 콘 bag** — 콘을 도로 위에 놓고 회피가 도는 기록
3. 각각 **3 랩 이상**, 되도록 같은 속도로

지금까지의 검증은 전부 **옛 파이프라인이 만든 흔들림이 찍힌 bag** 위에서 했다.
새 스택으로 달린 기록이 있어야 인지 평활이 필요한지 판단할 수 있다.
