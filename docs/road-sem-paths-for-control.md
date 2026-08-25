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

## 써도 되는 정도 — 시뮬

`20260823_212102_weave_slalom` 재생, 40 메시지:

| 경로 | 유효율 |
|---|---|
| `center` | **100%** |
| `right` | 98% |
| `line2` | 95% |
| `left` | 52% |
| `line1` | 30% |

`center` 경로 예: **47 점, 전방 0.12~1.38 m.**

좌측이 약한 것은 BEV 창(좌우 ±0.5 m)이 왼쪽 경계를 자주 자르기 때문이다. 한쪽만
관측되면 `bev.build_white_lane_result` 가 그 한쪽으로 중심을 유도한다 — 그래서
`center` 는 살아 있고 `line1` 만 약하다.

## 아직 믿으면 안 되는 것 — 실차

**실차 bag 에서는 `center` 유효율이 5% 수준이다.** 이유는 같다: 도로가 BEV 창보다
넓게 보이는 구간이 많아 양쪽 경계를 모두 관측하지 못한다.

즉 **이 토픽은 지금 시뮬 시험용이다.** 실차에 올리려면 BEV 창 크기와 판정 기준을
다시 잡아야 한다.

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
