# race-seunghyun final handoff

## Branch decision

`race_yuntae`에서 실차 bag으로 검증한 최종 인지·계획·제어 상태를
`race-seunghyun`의 기준으로 사용한다. 기존 `race-seunghyun` 포인터는
`backup/race-seunghyun-before-final-20260830`에 보존한다. 기존 브랜치의 검증되지
않은 후보 구현을 부분 merge하지 않고, 검증한 소스 트리를 그대로 옮긴다.

## What is active

- real-mix NCNN semantic road와 15도 카메라 자세
- 폭 `y=+-1.10 m`, 전방 `x=0.15~1.40 m` IPM BEV와 unknown 가능한 drivable grid
- 외곽 경계 2개, 차로 중심 2개, 전체 트랙 중심 1개의 안정화된 5선
- 차량 원점에서 시작하는 21점 곡률 제한 경로
- LiDAR 도로 위 장애물 필터, 두 scan 회피 시작, 직사각형 swept-footprint 충돌검사
- 장애물을 지나기 전 회피 역할 유지 및 연속 콘 직접 전환
- 전방 곡률 속도계획과 코너 안쪽 블렌딩
- Adaptive Pure Pursuit 기본 제어, Advanced Stanley rollback
- 출발 뒤 입력/경로 손실 시 마지막 조향 유지 `0.10 m/s` creep

## Removed legacy paths

- 별도 `amet_control` 패키지와 중복 `config/control.yaml`
- 검증용 Python `validation_controller.py`
- PP shadow publisher와 planning debug publisher
- 사용되지 않던 9/11개 횡오프셋 planner 설명 및 관련 dead structures
- 노드가 선언하지 않아 무시되던 speed-governor/corridor-guard launch knobs
- 발행자가 없던 run label 설정

정식 설정 파일은 `config/system.yaml` 하나다. 실차에서 직접 조절할 기본 knob는
`AMET_CRUISE_SPEED`, `AMET_MAXIMUM_SPEED`, `AMET_CONTROLLER_MODE`,
`AMET_CORNER_INSIDE_RATIO`, `AMET_ENABLE_AVOIDANCE`로 제한한다.

## Verification record

- `20260826_094102`: 엄격한 무장애 직선 연속쌍 53개, 조향 변화 최대 `1.66 deg`,
  0.8 m 전방 경로 횡이동 최대 `3.83 cm`
- `20260826_150900`: 엄격한 무장애 직선 연속쌍 52개, 조향 변화 최대 `1.84 deg`,
  0.8 m 전방 경로 횡이동 최대 `4.01 cm`
- 두 구간 모두 5 cm 초과 경로 점프와 직선 corner-inside 적용은 0회
- 컨테이너 planning/control 119 tests passed

이 결과는 bag 입력에 대한 연속성 검증이며 폐루프 완주 성능의 GT가 아니다. 빌드,
실행, rollback 및 실제 트랙 시험 순서는 [planning-control-runbook.md](planning-control-runbook.md)를
따른다.
