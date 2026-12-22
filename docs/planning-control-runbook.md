# Planning and control runbook

이 문서는 `archive/amet-2026/race-seunghyun`에서 이어진 `main`의 실차 프로필을 설명한다. 과거의 9/11개
횡오프셋 후보, 별도 `amet_control`, PP shadow, planning debug marker는 더 이상
실행 경로에 없다. 메시지 필드와 좌표계의 상세 계약은 [interfaces.md](interfaces.md)를
따른다.

## Active pipeline

1. `road_sem_node`가 한 번의 NCNN 추론과 IPM BEV 변환으로 도로 마스크, 노란선,
   좌우 외곽 경계를 계산한다.
2. 인지는 같은 트랙 단면에서 다음 5선을 만든다.
   `left_track_boundary`, `left_lane_center`, `track_center`,
   `right_lane_center`, `right_track_boundary`.
3. 외곽 경계는 직접 추종하지 않고 road envelope와 비상 한계에만 쓴다. 정상 후보는
   좌측 차로 중심, 트랙 중심, 우측 차로 중심 세 개다.
4. 각 성긴 4~6점 중심선은 차량 pose `(0,0)`, heading `0`에서 시작하는 곡률 제한
   cubic Bézier로 바뀌고 21점으로 샘플링된다.
5. LiDAR 장애물이 없으면 `track_center`가 기본이다. 장애물이 있으면 안전한 세 중심선
   중 중앙에서 가장 가까운 것을 선택하고, 모두 막혔을 때만 외곽 경계 안쪽의 비상
   한계를 검사한다.
6. 회피 중이 아니고 코너일 때만 중앙→안쪽 차로 중심→중앙 경로를 연속적으로
   블렌딩한다. 블렌딩 경로도 곡률·envelope·LiDAR swept-footprint 검사를 다시 받는다.
7. 선택된 21점 경로를 전방 곡률 속도계획과 Adaptive Pure Pursuit가 사용해 유일한
   `/cmd_vel`을 발행한다. Advanced Stanley는 rollback 모드다.

## Straight-road stability contract

- 무장애 직선에서는 `track_center`를 유지하고 corner-inside 블렌딩을 요청하지 않는다.
- 인지 5선은 관측된 트랙 위치에서 시작한다. 차량이 트랙 중앙에 있지 않아도 인지선을
  `(0,0)`으로 강제로 옮기지 않는다.
- 실제 차량이 따라갈 21점 joining path만 `(0,0)`에서 시작한다.
- 현재 5선이 순간적으로 짧거나 튀면 odometry로 보상한 전체 5선 메모리를 사용한다.
  서로 다른 선을 프레임마다 섞지 않고 corridor 전체를 원자적으로 교체한다.
- 21점 fit이 단순히 점 부족/짧은 지평 때문에 실패하면 성긴 선택선 방향을 이전 조향에
  제한적으로 섞는다. 곡률, 자기교차, road envelope 또는 장애물 검사 실패는 우회하지
  않는다.

회귀시험 `CornerInsideBlend.StraightRoadNeverRequestsOrMovesThePath`가 직선에서
블렌딩이 원 경로를 바꾸지 않는 것을 고정한다.

## Obstacle avoidance contract

- 새 회피는 `x <= 1.40 m`의 도로 위 LiDAR 장애물이 서로 다른 두 scan에서 확인될 때
  시작한다.
- 카메라 마스크가 콘을 검은 구멍으로 분할해도 경계 또는 장애물 주변 grid가 도로를
  지지하면 장애물을 보존한다. grid가 unknown이거나 화면 밖이면 안전하다고 가정하지
  않는다.
- 선택한 좌/우 회피 역할은 활성 콘이 차량 뒤를 안전하게 지날 때까지 유지한다. 뒤의
  다른 콘은 통과 거리를 늘리거나 중앙 복귀를 앞당길 수 없다.
- 활성 회피 중에는 현재 local horizon의 모든 LiDAR 장애물로 직사각형 차량 swept
  footprint를 검사한다. BEV 경계가 순간적으로 끊겨도 중앙 복귀가 콘을 가로지르지
  않는다.
- 활성 콘 통과 후 중앙 복귀 경로가 다음 콘에 막히면 중앙을 거치지 않고 그 scan에서
  안전한 좌/우 중심 경로를 다시 선택한다.

주요 실차 값은 `vehicle_half_length_m=0.135`, `vehicle_half_width_m=0.0975`,
`obstacle_clearance_margin_m=0.03`, `avoidance_confirm_frames=2`,
`pass_confirm_frames=2`다. 장애물 반경은 LiDAR 노드가 `/obstacles`에 한 번만 포함하며
planning에서 중복 가산하지 않는다.

## Controller and speed profile

- 기본: `controller_mode=pure_pursuit`
- rollback: `controller_mode=stanley`
- PP lookahead: `clamp(0.25 + 0.45 * speed, 0.25, 0.45) m`
- 코너 판정은 좌/우 부호가 아니라 곡률 절댓값을 사용한다. 진입 `0.55 m^-1`, 종료
  `0.35 m^-1`의 히스테리시스와 서로 다른 프레임 확인 횟수를 둔다.
- 전방 `0.20~1.20 m`의 강건한 곡률과 `planned_lateral_acceleration_mps2=0.80`으로
  속도 상한을 만들고 최대 감속도 envelope로 코너 전 감속을 시작한다.
- PP와 Stanley는 같은 경로 선택, 회피, 속도계획, 조향각·조향변화율·yaw-rate 제한을
  사용한다. 비교 시 종방향 조건은 동일하다.
- `corner_inside_ratio=0`이면 코너 안쪽 블렌딩을 끄고, `1`이어도 안쪽 차로 중심을
  넘지 않는다. 장애물 회피가 항상 우선한다.

출발 gate가 열린 뒤 lane, obstacle, odometry 또는 21점 경로가 일시적으로 사라져도
정지하지 않는다. 마지막 조향을 유지하며 `lane_loss_creep_speed_mps=0.10`으로 전진하고,
한 번도 정상 경로를 얻지 못했으면 저속 직진한다. 정지는 출발 전 또는
`enable_motion=false`일 때만 의도된 동작이다.

## 대회 로봇의 실행 환경

로봇 반납 후에는 아래 절차를 실차에서 검증하지 못했다. 기록을 재생하려면
[오프라인 재생 안내](../README.md#로봇-없이-다시-확인하기)를 따른다.

대회 진입점 `/home/physicar/physicar_ws/run.sh`는 팀 저장소의 스크립트를 명시적으로
source하는 얇은 wrapper다. 실제 설정과 launch 로직은 `2026-AMET/run.sh`에만 둔다.

```bash
cd /home/physicar/physicar_ws/2026-AMET
git switch main
git pull --ff-only origin main
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
```

바퀴를 띄운 정지 시험:

```bash
AMET_ENABLE_MOTION=false source /home/physicar/physicar_ws/run.sh
```

본주행 기본값은 PP, semantic road, LiDAR 회피 활성, cruise `0.6 m/s`, maximum
`0.8 m/s`, 신호등 40초 fallback이다.

```bash
AMET_ENABLE_MOTION=true source /home/physicar/physicar_ws/run.sh
```

Stanley rollback:

```bash
AMET_CONTROLLER_MODE=stanley AMET_ENABLE_MOTION=true \
  source /home/physicar/physicar_ws/run.sh
```

## Pre-track checks

```bash
ros2 topic hz /amet/perception/planning_lane
ros2 topic hz /obstacles
ros2 topic hz /odom
ros2 topic echo /traffic_light/green_flag --once
ros2 topic echo /cmd_vel
```

로그에서 `controller=pure_pursuit`, `motion ENABLED`, GREEN 또는 timeout release를
확인한다. `lane missing/stale`, `obstacles missing/stale`, `odometry missing/stale`가
계속 반복되면 트랙에 올리지 않고 해당 publisher와 QoS부터 수정한다.

## Verified scope and remaining gates

- ROS Jazzy 컨테이너에서 `amet_planning_control`, `amet_bringup` 빌드 성공
- planning/control 12개 test executable, 총 119개 test 통과
- 지정 실차 bag의 엄격한 무장애 직선 구간에서 5 cm 초과 0.8 m 전방 경로 점프 0회
- 직선에서 corner-inside 적용 0회
- YAML planning 파라미터와 C++ 선언이 정확히 일치하며 `run.sh`의 고정 launch 인자는
  모두 선언되어 있다.

bag은 open-loop 자료이므로 다음은 실제 트랙에서만 확정한다.

1. PP의 코너 외측 밀림과 이탈 복구
2. corner-inside 진입·종료 시점
3. 단일 콘 및 연속 콘에서 latch와 복귀 방향
4. `0.3 -> 0.5 -> 0.8 m/s` 단계별 조향 포화와 완주 안정성
