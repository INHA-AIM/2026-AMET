# 실차 road 3선 피팅

## 목적

`race_yuntae`의 독립 5선 `y = cubic(x)` 피팅은 가까운 노란 dash 하나나 세로에 가까운
직각 코너에서 계수가 크게 바뀌었다. `20260826_023842_full_track_no_obstacle` 주행에서는
raw yellow heading이 60도를 넘은 프레임이 유효 프레임의 9.4%, 조향 포화가 46%였다.

`race-seunghyun`의 실차 semantic 출력은 다음 세 경로만 유효하게 만든다.

- `PlanningLaneResult.path`: 공유 도로 중심 경로 4~6점
- `white_left_path`: 같은 경로에서 국소 법선 방향으로 만든 왼쪽 road 외곽
- `white_right_path`: 같은 경로에서 국소 법선 방향으로 만든 오른쪽 road 외곽

`white_center`, `white_line1`, `white_line2`는 명시적으로 invalid다. 기존 활성
`/amet/perception/planning_lane`과 `/cmd_vel`은 바꾸지 않으며, 검증 출력은
`/amet/perception/planning_lane_sem`과 `/amet/perception/road_corridor`에만 나간다.

## 피팅 방법

1. 원본 이미지 semantic mask의 좌우 외곽을 지면으로 직접 투영한다. 이미지 끝에 잘린
   점은 경계로 쓰지 않는다.
2. 각 외곽의 국소 tangent를 구하고, tangent의 법선 방향으로 차로 반폭 0.35m를 이동해
   중심 관측으로 바꾼다. `y +/- 0.35` 고정 보정은 쓰지 않는다.
3. 노란색은 line1/line2 직선 피팅값이 아니라 연결 성분당 centroid 한 점만 쓴다.
4. 좌·우·노란 소스를 각각 최대 12점으로 재표본화해 각 소스의 총 가중치를 같게 한다.
5. `P0=(0,0)`, `P1=(0.20,0)`을 고정한 parametric cubic Bézier의 P2/P3만 Huber IRLS로
   구한다. 이는 자유로운 `y=cubic(x)`가 아니어서 수직 코너에서도 특이해지지 않는다.
6. 노란점은 semantic 중심과 중앙값 0.12m 이내에서 동의할 때만 결합한다. 결합 후 곡선이
   비정상이면 semantic-only로 즉시 강등한다.
7. 한쪽 외곽이 코너 정점에서 끝나지만 연결된 노란 dash가 3개 이상이면 노란 component
   곡선을 저신뢰 degraded 경로로 쓴다. 한두 dash만으로는 이 경로에 들어갈 수 없다.
8. 0.20, 0.35, 0.50, 0.70, 0.95, 1.20m 호 길이에서 최대 6점을 낸다. 좌우 외곽은 이
   한 곡선의 법선으로 함께 만들기 때문에 세 선이 서로 다른 방향으로 튈 수 없다.
9. 정상 프레임은 odom 보상 후 점 innovation을 0.07m로 제한하고 EMA(alpha=0.7)한다.
   dropout은 최대 3프레임만 odom으로 전파하고, 그 이상은 invalid로 바꾼다.

## 실차 bag 검증

- 입력: `20260826_023842_full_track_no_obstacle`, 카메라 tilt 실측 15도
- 모델: `models/road_segmentation/v4_real_mix/best_ncnn_model`
- 실제 ROS 노드 + `/odom` + semantic/CV fallback, 1배속 1,175프레임
- 기록: `data/review/20260826_three_line_v1/recorded_v4`
- 검토 이미지: `data/review/20260826_three_line_v1/final_overlays`

| 지표 | 결과 | 기준 |
|---|---:|---:|
| 경로 유효율 | 96.5% | 90% 이상 |
| 유효/무효 전환 | 7.7회/분 | 12 이하 |
| 처리율 | 15.0fps | 10fps 이상 |
| CV fallback | 4.0% | 20% 이하 |
| 발행 간격 p95 | 75ms | 100ms 이하 |
| 최대 공백 | 112ms | 200ms 이하 |
| 전체 처리 중앙값 | 16.1ms | 66.7ms 이하 |

오버레이에서 흰색은 두 road 외곽, 노란색은 공유 중심이다. 이 결과는 shadow 검증이며
아직 새 제어기나 `/cmd_vel`에는 연결하지 않았다.
