# 제어팀용 — road Sem 이 내는 경로 토픽 (2026-08-25)

> ## ⚠️ 검증 상태: **미검증**
>
> 아래 유효율은 **bag 재생으로 잰 자기 진단 수치**다. 다음이 아직 안 됐다:
>
> * **경로가 실제로 도로 위에 있는지 눈으로 확인하지 않았다.** 유효율이 높아도
>   경로가 엉뚱한 곳에 있을 수 있다 — 자기 진단은 그걸 못 잡는다
> * 시뮬 주행·실차 주행에서 **제어기를 물려 돌려본 적이 없다**
> * `left`/`line1` 이 약한 것(실차 50%/7%)이 제어에 어떤 영향인지 모른다
>
> **이 상태로 실차 주행에 쓰면 안 된다.** 제어기 테스트용으로 먼저 보고,
> 육안 확인과 주행 검증을 거친 뒤에 판단한다.

## 주행 스택에서 쓰는 법 — `road_source`

`planning_lane` 을 낼 소스를 하나 고른다.

```bash
ros2 launch amet_bringup amet.launch.py profile:=sim road_source:=sem   # 학습 마스크
ros2 launch amet_bringup amet.launch.py profile:=sim road_source:=cv    # 기존 HSV (기본)
```

`sem` 이면 `road_sem_node` 가 **`/amet/perception/planning_lane` 에 직접** 낸다.
판제는 이 메시지의 `white_center_valid`, `white_center_heading_rad`,
`white_center_path`를 기준경로로 사용한다. `white_center`가 무효이면 기존 노란선으로
되돌아가지 않고 안전 정지한다.

> **둘을 같이 띄우면 안 된다.** 같은 토픽에 발행자가 둘이 붙으면 판제가 두 소스의
> 메시지를 번갈아 받아 어느 쪽보다도 나빠진다. 그래서 launch 가 **정확히 하나만**
> 띄운다 (확인: `ros2 topic info /amet/perception/planning_lane` 의 Publisher count 가 1).

`bev_node` 는 `planning_lane` 말고 **`/camera/tilt` 도 발행한다.** `sem` 으로 바꾸면
그게 사라지므로 launch 가 `camera_pose_hold` 를 대신 띄운다 — 카메라 각도가 안 잡히면
지면 투영과 BEV 가 통째로 어긋난다.

## 단독으로 띄우는 법

```bash
ros2 launch amet_bringup road_sem.launch.py profile:=sim
```

**모델 인자가 필요 없다.** 기본이 `real_mix_v1`(실차 40% + 시뮬 60% 혼합 학습)이고,
`models/road_segmentation/` 이 패키지 share 로 설치되므로 실행 위치와 빌드 방식에
상관없이 풀린다. 다른 모델을 쓰려면:

```bash
ros2 launch amet_bringup road_sem.launch.py profile:=sim \
    model_path:=$PWD/models/road_segmentation/v3_binary/best_ncnn_model
```

| 모델 | 시뮬 holdout mIoU | 실차 holdout mIoU | 추론 |
|---|---|---|---|
| **real_mix_v1** (기본) | 0.99258 | **0.97109** | 4.76 ms |
| v3_binary | 0.99328 | — (시뮬 전용 학습) | 5.14 ms |

두 모델은 같은 `yolo26n-sem` 구조를 이어받아 fine-tune 한 것이라 **연산량이 같다**
(export `imgsz [192, 320]`, `model.ncnn.bin` 둘 다 6.0 MB).

## 무엇이 바뀌었나

`road_sem_node` 가 `PlanningLaneResult` 의 **다섯 경로를 채우기 시작했다.**

```
white_left_path    외곽 경계 (좌)
white_right_path   외곽 경계 (우)
white_center_path  전체 차로 중심
white_line1_path   1 차로 중심
white_line2_path   2 차로 중심
```

전에는 이 필드가 전부 `invalid` 로 나갔다. 현재 판제 기준경로는 HSV 노란선 `path`가
아니라 학습 마스크에서 만든 `white_center_path`다. 이름의 `white_`는 역사적 잔재로
읽으면 된다.

## 어떻게 만드나

BEV 마스크의 **행별 좌·우 끝**이 외곽 경계다. 거기서 `bev.py` 의 기존 유도 코드를
그대로 재사용한다 — 안쪽으로 0.35 m 밀면 중심, 0.175 m 밀면 각 차로 중심
(차로폭 0.7 m). 좌우 짝 검사와 품질 평가도 원래 코드 그대로다.

## 어디까지 나오나 — 실측

같은 세션을 재생해 150 메시지에서 각 경로의 `valid` 비율을 셌다.

| 경로 | 실차 `20260825_171345` | 시뮬 `weave_slalom` |
|---|---|---|
| `center` | **61%** | 69% |
| `right` | 61% | 65% |
| `line2` | 55% | 61% |
| `left` | 50% | 48% |
| `line1` | 7% | 35% |

`left` 가 약한 것은 도로가 차량 왼쪽으로 쓸릴 때 화면 밖으로 나가기 때문이다.
한쪽만 관측되면 `bev.build_white_lane_result` 가 그 한쪽으로 중심을 유도한다 —
그래서 `center` 는 살아 있고 `line1` 만 크게 떨어진다.

**나머지 40% 는 경계 추출이 아니라 그 앞 단계에서 떨어진다.** 시맨틱 gate
(`implausible_width` / `empty` / `insufficient_near_rows`) 를 못 넘어 CV fallback 으로
간 프레임들이다. 거기서는 CV 마스크에서 경계를 뽑으므로 품질이 기존 방식과 같다.

### 왜 이미지에서 뽑나 — 처음엔 BEV 였다

처음 구현은 BEV 격자에서 경계를 뽑았다. 실차에서 `center` 유효율이 **5%** 였다.
모델이 나쁜 줄 알았는데 아니었다. 실차 bag 60 프레임 964 행을 재보니:

    마스크 폭 중앙값 0.72 m      <- 규격 0.7 m 와 일치한다. **모델은 정확하다**
    왼쪽 끝 y 90% 지점 +1.06 m   <- 코너에서 도로가 옆으로 쓸려 나간다
    양쪽 끝이 ±0.5 m 안에 든 행   63.8%

**BEV 창(좌우 ±0.5 m)이 도로보다 좁았던 것**이다. 창을 넓히면 remap 비용이
그만큼 늘어난다(±1.2 m 면 열이 2.4 배). 대신 마스크 행별 끝점을 **지면으로 직접
투영**하면 창 제약이 사라지고 remap 도 필요 없다. 5% -> 61% 가 됐다.

판제에 나가는 `drivable_data` 격자는 **그대로 BEV** 를 쓴다 — 계약이 바뀌지 않는다.

`pixel_to_ground()` 는 `bev.ground_to_pixel()` 의 정확한 역이고, 같은
`R_BASE_FROM_OPTICAL`·`CAMERA_POSITION` 을 쓴다. 왕복 테스트로 고정했다 —
좌표계가 어긋나면 경로와 격자가 서로 다른 곳을 말하게 된다.

### 화각은 넘을 수 없다

아주 가까운 곳의 넓은 도로는 화면 밖으로 나간다. 그때는 `clipped` 로 걸러진다 —
**시야의 끝을 도로의 끝으로 지어내면 판제가 있지도 않은 벽을 피한다.**

## 끄는 법

```bash
ros2 run amet_perception road_sem_node --ros-args … -p publish_boundary_paths:=false
```

끄면 다섯 경로가 전부 `invalid`로 나가므로 현재 판제는 안전 정지한다.

## 진단

`/amet_road_sem/diagnostics` 의 `boundary` 에 왜 안 나왔는지가 들어 있다.

| 사유 | 뜻 | 고치는 방향 |
|---|---|---|
| `clipped` | BEV 창에 닿아 경계를 못 봤다 | 창을 넓히거나 카메라 각도 |
| `too_few_points` | 마스크가 비었거나 너무 작다 | 모델·게이트 |
| `span_too_short` | 관측이 짧아 방향을 못 정한다 | 위 둘의 결과 |

`*_span_m` 은 그 경계가 전방으로 몇 m 를 걸쳐 관측됐는지다. **이 값이 신뢰도를
가른다** — 처음에는 "잘린 비율"로 걸렀는데, 그러면 전방 0.45~0.58 m 짜리 **13 cm
중심선**이 통과했다. 판제가 그걸로 조향하면 안 된다.

## 곁들여 고친 것

`_report_if_due()` 가 심각도를 변수에 담아 한 지점에서 로깅했다. rclpy 는 같은 호출
지점의 심각도가 바뀌면 예외를 던지는데, 그 예외가 카운터 초기화 **전에** 나서
**건강 상태가 한 번 뒤집히면 이후 모든 프레임이 계속 실패**했다(실측 10 초에 135 건).
호출 지점을 나누고, 보고 실패가 프레임 처리를 죽이지 않도록 격리했다.
