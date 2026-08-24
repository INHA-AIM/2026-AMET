# v15 시뮬 통합 검증

`v15_refined`의 학습·NCNN 변환·배포 모델 등록은 끝났다. 이 문서는 모델의 val mAP가
아니라 실제 검출 노드 전체를 시뮬에서 검증하는 절차다. 현재 남은 작업은 아래 세 장면을
새 모델로 녹화하고 `validate_sim.py`의 합격 판정을 받는 것이다.

## 준비 상태

- 모델: `models/object_detection/v15_refined/best_ncnn_model`
- 설정: `config/sim/detector.yaml`, `conf=0.25`, `imgsz=320`
- 판정 도구: `tools/perception/validate_sim.py`
- 순수 로직 테스트: `tools/perception/test_validate_sim.py`
- v12 기준선 bag 3개로 판정 결과 재현 완료
- v15 시뮬 bag 녹화: **아직 안 함**

road 관련 노드나 실험은 이 검증에 필요하지 않다. 카메라 자세 고정과 시뮬 정답 발행은
[`perception-s2-runbook.md`](./perception-s2-runbook.md) §0~§3을 따른다.

## 1. 검출기 실행

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash

ros2 launch amet_bringup detector.launch.py profile:=sim \
  model_path:=$PWD/models/object_detection/v15_refined/best_ncnn_model
```

모델 로드·워밍업이 끝나고 다음 토픽이 나오는지 확인한다.

```bash
ros2 topic list | grep -E 'amet/perception/state|amet_detector/latency|traffic_light/green_flag'
```

## 2. 장면별 녹화

검출기 출력은 `record_session.sh`의 기본 토픽이 아니므로 `EXTRA_TOPICS`를 반드시 준다.

```bash
export EXTRA_TOPICS="/amet/perception/state /amet_detector/latency /traffic_light/green_flag"

# 장면에 맞게 TAG만 바꿔 세 번 실행한다.
TAG=v15_start_line ./tools/perception/data_collection/record_session.sh
TAG=v15_slalom    ./tools/perception/data_collection/record_session.sh
TAG=v15_scattered ./tools/perception/data_collection/record_session.sh
```

| 장면 | 조작 | 확인 대상 |
|---|---|---|
| `start_line` | 빨강에서 정지 후 초록으로 한 번 전환 | 거짓 GO, GREEN 반응, 래치 |
| `slalom` | 콘 사이를 천천히 좌우로 주행 | 방위 부호·거리·3 m 이내 recall |
| `scattered` | 콘을 고정해 두고 한 바퀴 | 유령 검출과 근거리 recall |

세션 사이에는 검출기를 재시작하는 것이 가장 안전하다. 재시작하지 않을 때는 다음 명령으로
지난 주행의 출발 래치를 명시적으로 푼다.

```bash
ros2 topic pub --once /amet_detector/reset_green_flag std_msgs/msg/Empty '{}'
```

## 3. 판정

Codespaces/ROS 환경에서는 그대로 실행한다. ROS가 없는 학습 PC에서는 먼저
`pip install -r tools/perception/dataset/requirements.txt`가 필요하다.

```bash
python3 tools/perception/test_validate_sim.py

python3 tools/perception/validate_sim.py data/sessions/<v15_start_line>/bag
python3 tools/perception/validate_sim.py data/sessions/<v15_slalom>/bag
python3 tools/perception/validate_sim.py data/sessions/<v15_scattered>/bag
```

필수 토픽이 빠졌거나 메시지가 비어 있으면 판정 도구는 즉시 실패한다. 세 실행 모두 종료
코드 0이어야 채택한다. 주요 기준은 지연 중앙값 66.7 ms 이하, 처리율 13 fps 이상,
방위 오차 5도 이하, 3 m 이내 거리 오차 0.6 m 이하, 콘 recall 0.95 이상, 거짓 GO 0이다.

## 4. v12 기준선

기존 세션으로 판정 도구를 회귀 검증한 값이다. `weave_slalom`과 `cones_scattered`의 전체
판정은 과거 `green_flag=true`가 이월된 것을 올바르게 잡아 불합격이었다. 검출 성능 항목은
아래와 같이 통과했다.

| 세션 | 지연 중앙값 | 방위 오차 | 거리 오차(≤3 m) | 콘 recall | 유령 검출 |
|---|---:|---:|---:|---:|---:|
| `red2green` | 30.6 ms | 0.40° | 0.13 m | 1.000 | 0.042 |
| `weave_slalom` | 31.4 ms | 0.56° | 0.21 m | 1.000 | 0.031 |
| `cones_scattered` | 33.4 ms | 0.55° | 0.13 m | 1.000 | 0.059 |

v15 결과에서는 위 기준선과 특히 유령 검출 비율을 비교한다.
