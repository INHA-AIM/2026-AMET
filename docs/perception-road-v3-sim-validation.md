# Road Sem v3 시뮬 shadow 검증

## 결론

시뮬에서 확인할 후보는 `road_binary_v3` NCNN이다. 모델은 워크스페이스의
`runs/semantic/road_binary_v3/weights/best_ncnn_model`에 유지하고, 아직 `models/`에는
등록하지 않는다. 전용 validation launch는 planning 결과를 전혀 발행하지 않고 모델 진단과
debug 영상만 발행한다. 기존 `/amet/perception/planning_lane` 기반 주행은 그대로 유지된다.

## detection 검증과의 격리

v3 검증은 기존 `amet.launch.py`나 `detector.launch.py`에 포함하지 않는다. 아래 ML 명령은
`--no-deps`로 road Sem 컨테이너만 시작하며 detection 모델이나 detector node를 로드하지 않는다.

| 항목 | detection 검증 | road v3 검증 |
|---|---|---|
| 실행 | `detector.launch.py` | `road_sem_v3_validation.launch.py` |
| 모델 | `models/object_detection/...` | `/runs/semantic/road_binary_v3/...` |
| planning 결과 | detector 계약 topic | **발행 안 함** |
| 영상 | detector debug topic | `/amet_road_sem_v3_validation/debug/compressed` |

둘은 같은 카메라 입력만 읽고 출력·노드·모델 경로는 겹치지 않는다. 성능 수치를 비교할 때는
한 번에 하나만 띄우고, 통합 부하를 볼 때만 명시적으로 동시에 실행한다. road v3를 종료해도
기존 `/amet/perception/planning_lane` 기반 주행은 그대로 유지된다. validation에서는 CV
fallback도 끈다. 예측이 gate를 통과하지 못하면 raw mask를 그대로 보여주고 진단 source를
`semantic_invalid`로 표시하므로 모델 실패가 기존 CV 결과에 가려지지 않는다.

## v2 대비 선택 근거

두 모델을 v3 holdout 1,714장과, 학습에 포함되지 않은 bag 표본 2,600장(13 세션 × 최대
200장)에서 같은 정답으로 비교했다.

| 평가 | 지표 | v2 | v3 |
|---|---|---:|---:|
| v3 holdout | IoU | 0.984653 | **0.984958** |
| v3 holdout | 경계 절대오차 p95 | 0.020 m | **0.015 m** |
| v3 holdout | 5 cm 초과 바깥 침범률 | 0.5262% | **0.4492%** |
| bag 2,600장 | IoU | 0.990564 | **0.991727** |
| bag 2,600장 | 경계 절대오차 p95 | 0.020 m | **0.015 m** |
| bag 2,600장 | runtime accept | 87.19% | **87.38%** |
| bag 2,600장 | surface recall p05 | 98.79% | **99.16%** |

v3는 13개 세션 모두에서 IoU가 높았다. 다만 bag의 5 cm 초과 바깥 침범률은 v2 0.0936%,
v3 0.2285%로 v3가 더 공격적이다. 전체 기준 0.5% 아래지만, 콘 분산 세션의 v3 값은
0.9602%였으므로 시뮬에서 잔디 쪽 확장을 특히 확인한다.

NCNN은 PT와 class-map IoU 0.999994로 동일하다. v3 holdout의 connected/empty gate는
통과하지 못했지만, 정답 자체의 connected/plausible 비율도 58.98%에 불과하다. 차로에 일부
걸친 offset 장면을 정상 주행 폭 gate로 판정한 영향이 크므로, 이 단계에서는 등록 대신 CV
fallback도 사용하지 않는 raw 시각화 검증만 한다.

## bag ROS 재생 결과

`20260824_083924_v15_auto_lap`의 처음 60초를 ROS clock과 카메라 압축 topic으로 재생했다.

- 진단 854/854: `source=semantic`, `semantic_gate=ok`, `lane_valid=true`
- CV fallback 0회, dropped callback 0회, keep ratio 1.0
- 처리율 중앙값 14.19 fps, 출력 topic 약 14.33 Hz
- NCNN 추론 중앙값 14.29 ms
- 전체 처리 p95 보고값 중앙값 18.13 ms, 최댓값 19.01 ms

기록 bag이 한꺼번에 전달되는 구간 때문에 publish gap은 최대 342.4 ms였지만, 계산 p95는
20 ms 아래이고 drop은 없었다. 원본 로그와 요약은 워크스페이스
`runs/semantic/road_binary_v3/ros_bag_replay_v15_60s_fixed/`에 있다.

최종 visualization-only launch에서도 같은 bag을 10초 smoke 재생했다. debug 영상은 약
14.22 Hz, 추론 중앙값 13.95 ms, 전체 처리 p95 최대 18.33 ms였고 callback drop,
fallback, `semantic_invalid`는 모두 0이었다. ROS node info에서 planning publisher가 없고
debug·diagnostics·latency publisher만 있는 것도 확인했다.

## 컨테이너 준비

ML 이미지는 CPU 전용 PyTorch 2.13.0, Ultralytics 8.4.126, NCNN 1.0.20260526을 포함한다.
Compose의 ML profile은 워크스페이스 상위 `runs`를 컨테이너 `/runs`에 읽기 전용으로
마운트한다. 첫 실행이나 의존성 변경 뒤에는 다음을 실행한다.

```bash
docker compose --profile ml build ml
```

ML 이미지의 `colcon` 래퍼는 `/opt/amet-ml/bin/python`으로 패키지를 빌드한다. 따라서 설치된
`road_sem_node`도 ML 가상환경을 사용한다.

## 시뮬 shadow 실행

시뮬레이터와 기존 주행 stack을 평소와 같이 띄운 다음 repo 루트의 별도 터미널에서 실행한다.
Compose는 host network와 같은 `ROS_DOMAIN_ID`를 사용한다.

```bash
docker compose --profile ml run --rm --no-deps ml bash -lc '
  colcon build --symlink-install --packages-up-to amet_perception amet_bringup &&
  source install/setup.bash &&
  ros2 launch amet_bringup road_sem_v3_validation.launch.py
'
```

다른 터미널에서 관찰한다.

```bash
docker compose --profile ml run --rm --no-deps ml bash -lc '
  source install/setup.bash &&
  ros2 topic hz /amet_road_sem_v3_validation/debug/compressed
'

docker compose --profile ml run --rm --no-deps ml bash -lc '
  source install/setup.bash &&
  ros2 topic echo /amet_road_sem_v3_validation/latency
'

docker compose --profile ml run --rm --no-deps ml bash -lc '
  source install/setup.bash &&
  ros2 topic echo /amet_road_sem_v3_validation/diagnostics
'
```

시각화 topic은 `/amet_road_sem_v3_validation/debug/compressed`다. 차로 중앙, offset 복귀,
코너, 콘 옆을
통과할 때 mask가 흰 경계선 바깥 잔디로 번지는지와 `source=semantic_invalid`가 발생하는
장면을 본다.

시뮬 shadow 합격 기준은 semantic ≥10 Hz, 계산 p95 ≤100 ms, callback drop 0, 정상 차로에서
`semantic_invalid`가 반복되지 않는 것이다. 이 검증 전에는 공통 launch나 활성 planning
topic을 바꾸지 않는다.
