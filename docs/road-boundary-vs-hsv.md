# 다섯 선을 두 소스로 만들어 비교한다 (2026-08-25)

## 무엇을 나란히 두나

`PlanningLaneResult` 의 다섯 경로(`white_left/right/center/line1/line2`)를 **두 가지
근거**로 만들어 **서로 다른 토픽**에 싣는다. 판제는 `input_topic` 하나만 구독하므로
어느 쪽을 볼지는 런치 인자로 고른다.

| | 근거 | 토픽 | 노드 |
|---|---|---|---|
| **HSV** (기존) | 흰 페인트 색 임계 | `/amet/perception/planning_lane` | `bev_node` |
| **시맨틱** (신규) | 학습 road 마스크 | `/amet/perception/planning_lane_sem` | `road_sem_node` |

**HSV 쪽은 한 줄도 바뀌지 않았다.** 대체가 아니라 비교다.

## 왜 시맨틱이 더 강건할 수 있나

HSV 흰선은 색 임계라 조도·반사·페인트 상태에 그대로 흔들린다. 학습 마스크는 도로
영역 자체를 내므로 흰선이 흐리거나 끊겨도 경계가 나온다.

다만 시맨틱은 **도로 영역**이지 차선이 아니다. 1·2 차로를 가르려면 여전히 노란
중앙선이 필요하고, 그건 두 경로가 똑같이 쓴다.

## 어떻게 만드나

마스크의 **행별 좌·우 끝**을 지면으로 투영해 경계 점열을 만들고, 그 뒤는
`bev.py` 의 기존 유도를 **그대로 재사용**한다 — 안쪽으로 0.35 m 밀면 중심,
0.175 m 밀면 각 차로 중심(차로폭 0.7 m), 좌우 짝 검사와 품질 평가도 원래 코드다.

### BEV 가 아니라 이미지에서 뽑는다

처음엔 BEV 격자에서 뽑았고 실차에서 `center` 유효율이 **5%** 였다. 실차 bag
964 행 실측:

    마스크 폭 중앙값 0.72 m      <- 규격 0.7 m 와 일치. 모델은 정확하다
    왼쪽 끝 y 90% 지점 +1.06 m   <- 코너에서 도로가 옆으로 쓸려 나간다
    양쪽 끝이 ±0.5 m 안에 든 행   63.8%

**BEV 창(좌우 ±0.5 m)이 도로보다 좁았던 것**이다. 이미지에서 직접 투영하니
5% -> 61% 가 됐다. 판제에 나가는 `drivable_data` 격자는 그대로 BEV 다.

### 카메라 보정이 먼저다

`bev.py` 의 투영 상수는 Gazebo 유도값이다. 실차에서는 다르다:

| | 시뮬(기본) | 실차 |
|---|---|---|
| `fx` / `fy` | 201.39 | **261.559** |
| `cx` / `cy` | 240.0 / 180.0 | **231.820 / 169.603** |
| 피치 | 17 deg (영상 정합 경험값) | **15 deg** (물리각) |
| 높이 | 0.1382 m | 0.1382 m (그대로 맞음) |

보정 전에는 곧은 평행 경계가 BEV 에서 **V 자로 벌어졌다.** 피치는 도로 폭 0.70 m 로
역산했다 — 폭의 절대값이 높이를, 거리에 따른 폭 변화가 0 인 것이 피치를 정한다:

    피치   폭 중앙값   폭 기울기
    13     0.846      +0.121
    15     0.690      +0.020   <- 둘 다 맞는 유일한 값
    17     0.562      -0.164   <- bev.py 기본값
    19     0.454      -0.334

값은 `config/<profile>/road_sem.yaml` 에 있고 **실행 시 주입**한다. 넣지 않으면
시뮬 값이 유지되므로 `bev_node` 는 영향이 없다.

## 비교하는 법

```bash
# 1) 눈으로 — 실차 bag 을 재생해 경로를 BEV 에 그린다
python3 tools/perception/dataset/render_road_paths_review.py \
    --bag data/sessions/<세션>/bag \
    --model models/road_segmentation/v4_real_mix/best_ncnn_model \
    --fx 261.559 --fy 261.559 --cx 231.820 --cy 169.603 \
    --pitch 15.0 --height 0.1382 \
    --out /tmp/paths_review
```

```bash
# 2) 수치로 — 두 토픽의 valid 비율을 같은 주행에서 센다
ros2 topic echo /amet/perception/planning_lane      --field white_center_valid
ros2 topic echo /amet/perception/planning_lane_sem  --field white_center_valid
```

```bash
# 3) 제어로 — 판제가 볼 토픽만 바꿔 같은 코스를 돈다
ros2 launch ... input_topic:=/amet/perception/planning_lane       # HSV
ros2 launch ... input_topic:=/amet/perception/planning_lane_sem   # 시맨틱
```

## 지금까지 나온 수치 — 아직 미검증이다

실차 `20260825_171345` 재생 150 메시지, 시맨틱 쪽:

| 경로 | 유효율 |
|---|---|
| `center` | 61% |
| `right` | 61% |
| `line2` | 55% |
| `left` | 50% |
| `line1` | 7% |

나머지 40% 는 경계 추출이 아니라 그 앞 시맨틱 gate 에서 떨어진다.

> ⚠️ **이건 자기 진단 수치다.** 경로가 실제로 도로 위에 있는지는 `render_road_paths_review.py`
> 로 **눈으로 봐야** 알 수 있다. 유효율이 높아도 경로가 엉뚱한 곳일 수 있다.
>
> 특히 확인이 남은 것: **한쪽 경계만 관측될 때 `center` 가 그쪽으로 치우친다.**
> `left` 50% / `right` 61% 라 절반 가까이가 한쪽만 있는 상태다. 그 경우
> `bev.build_white_lane_result` 가 관측된 쪽에서 0.35 m 안으로 밀어 중심을 만드는데,
> 반대쪽이 실제로 어디인지는 모르는 채로 만든 값이다.

---

## 학습 모델로 주행해 보기 (2026-08-26)

```bash
ros2 launch amet_bringup amet.launch.py enable_motion:=true road_source:=sem
```

`road_sem_node` 가 **`/amet/perception/planning_lane` 에 직접** 낸다. 판제는 그대로
그 토픽을 구독하므로 **제어기 쪽 변경이 없다.** 모델 인자도 필요 없다 —
기본이 `v4_real_mix` 이고 `models/road_segmentation/` 이 패키지 share 로 설치된다.

| 인자 | 기본 | 동작 |
|---|---|---|
| `road_source:=cv` | **기본값** | `bev_node`. **지금까지와 완전히 같다** |
| `road_source:=sem` | | `road_sem_node` + `camera_pose_hold` |

**정확히 하나만 뜬다.** 둘 다 띄우면 같은 토픽에 발행자가 둘 붙어 판제가 두 소스를
번갈아 받는다 — 어느 쪽보다도 나쁘다.

`bev_node` 는 `planning_lane` 말고 **`/camera/tilt` 도 발행한다.** `sem` 에서는 그게
사라지므로 launch 가 `camera_pose_hold` 를 대신 띄운다. 카메라 각도가 안 잡히면
지면 투영과 BEV 가 통째로 어긋난다.

### 실차 bag 재생으로 확인한 것

| | `cv` (기본) | `sem` |
|---|---|---|
| `planning_lane` | 15.1 Hz | 30.9 Hz |
| `cmd_vel` | 39.5 Hz | 30.5 Hz |
| `obstacles` | 19.9 Hz | 14.5 Hz |
| 다섯 경로 | 전부 `false` | `center`/`left`/`line1` **true** |
| 스택 오류 | (기존과 동일) | **0** |

`cv` 에서 다섯 경로가 전부 `false` 인 것은 `bev_node` 가
`RuntimeError: No subscriber found on /camera/tilt` 로 죽기 때문이다. 시뮬의
`ros_gz_bridge` 가 그 구독자인데 bag 재생만으로는 없다. **실차에서도 차량
드라이버가 그 토픽을 구독하지 않으면 같은 이유로 죽는다** — 확인이 필요하다.

판제(`main.cpp`)가 `white_center` 를 기준경로로 쓰므로, `cv` 로 돌리면서
`bev_node` 가 죽으면 **판제는 기준경로 없이 도는 상태**가 된다.

### 남은 것

여전히 **미검증**이다. 위 수치는 bag 재생이고, 실제 주행에서 조향이 어떻게
되는지는 보지 않았다. 시각화(`render_road_paths_review.py`)로 경로가 도로 위에
있는지부터 눈으로 확인한다.
