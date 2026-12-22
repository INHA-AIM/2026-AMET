# AMET 자율주행 스택

2026 AMET 대회가 끝난 뒤 실차 코드를 기준으로 정리한 ROS 2 Jazzy 워크스페이스입니다.
현재 실행과 개발은 `main`에서 시작하세요. 로봇은 반납했고 주최 측 시뮬레이터 서비스는
종료됐습니다. 가상 센서로 입출력과 정지를 시험하거나, 별도로 보관한 bag으로
경로 선택과 제어 출력을 재현할 수 있습니다.

## 대회 당시 코드 찾기

| 참고할 내용 | 보존 태그 | 커밋 |
|---|---|---|
| 대회 후 정리한 실차 코드 | `archive/amet-2026/race-seunghyun` | `e902af5` |
| 주최 측 시뮬레이터용 이전 main | `archive/amet-2026/main` | `eff4550` |
| 정리 전 원격 race_yuntae | `archive/amet-2026/race_yuntae` | `d02fa60` |

다른 실험도 `archive/amet-2026/<원래 브랜치명>`으로 찾을 수 있습니다.
보존 태그는 당시 코드를 기록하며, 각 실험의 성공 여부는 별도로 확인해야 합니다.
이전 버전은 주행이 기본으로 허용될 수 있습니다. 코드를 비교하려면 다음 명령을 사용하세요.

```bash
git fetch origin --tags
git tag --list 'archive/amet-2026/*'
git diff --stat archive/amet-2026/race-seunghyun..main
```

[실차 인수인계](docs/race-seunghyun-handoff.md)와 [제어 구조](docs/planning-control-runbook.md)를 함께 보세요.

## 로봇 없이 다시 확인하기

데이터 백업을 복원한 다음 저장소 루트에서 실행합니다. Python 3.12, C++17
컴파일러와 `rosbags`가 필요합니다. 주최 측 서비스에 연결하지 않습니다.

```bash
python3 -m venv .venv
.venv/bin/python -m pip install rosbags==0.11.5
./run.sh replay 20260826_094102
./run.sh replay 20260824_083924_v15_auto_lap
```

`data/sessions.csv`에서 `planning_lane_count`가 양수인 세션을 고릅니다.
다른 위치의 bag 디렉터리를 직접 지정하거나 `AMET_SESSION_ROOT`를 설정해도 됩니다.
재생은 기록된 유효 주 경로와 가까운 시각의 장애물·주행 상태를 사용합니다.
C++ 플래너와 제어기가 계산한 값은 `runs/replay/<세션>-*/commands.tsv`에 남습니다.
첫 네 열은 프레임 번호, 경로 역할, 조향각(rad), 속도(m/s)입니다. ROS 토픽은 발행하지
않습니다. 카메라 추론, 실차 출발 게이트, 폐루프 주행은 이 검사 범위 밖입니다.

## 실행 모드

| 명령 | 동작 |
|---|---|
| `./run.sh build` | Jazzy에서 전체 워크스페이스 빌드 |
| `./run.sh test` | 전체 빌드·테스트와 가상 입력 중단 후 정지 검사 |
| `./run.sh mock` | 가상 센서와 별도 명령 토픽 `/amet/mock/cmd_vel` 사용 |
| `./run.sh vehicle` | 실차 환경에서 주행 차단 상태로 실행. 카메라 자세 명령은 발행 가능 |
| `./run.sh vehicle --enable-motion` | 실차 주행 허용. 대회 설정상 초록 신호가 없어도 40초 후 출발 가능 |

실차는 반납되어 현재 코드의 물리 동작을 검증하지 못했습니다. 배포 전 모델과
센서 보정, 정지 장치, 신호 대기 조건을 다시 검증하세요. `AMET_START_TIMEOUT=-1`은
초록 신호까지 기다립니다. 실차 인지는 Ultralytics와 NCNN 런타임도 필요합니다.

## 설정과 데이터 구분

| 용도 | 위치 | 적용 범위 |
|---|---|---|
| 실차 도로 인식 | [vehicle/road_sem.yaml](config/vehicle/road_sem.yaml) | 통합 실행과 단독 비교 실행의 공통 보정 |
| 카메라 자세, LiDAR, 계획·제어 | [system.yaml](config/system.yaml) | 실차와 mock이 LiDAR 및 제어 설정을 공유 |
| 가상 센서 시험 | [mock/system.yaml](config/mock/system.yaml) | 센서 입력과 시험용 인지 노드 |
| 주최 측 시뮬 기록 | [sim](config/sim), [world](config/world) | 과거 라벨·월드 분석용. ROS 설치 대상에서 제외 |
| 학습·평가 | [tools/perception](tools/perception), [모델 목록](models/manifest.yaml) | 실차와 시뮬 데이터로 학습한 `v4_real_mix` 사용 |

`./run.sh vehicle`과 `ros2 launch amet_bringup amet.launch.py profile:=vehicle`은
같은 도로 인식 노드와 [실차 보정](docs/camera-calibration.md)을 사용합니다.
통합 실행은 `/amet/perception/planning_lane`, 단독 `road_sem.launch.py`는
비교용 `/amet/perception/planning_lane_sem`으로 발행합니다.
`run.sh`는 순항·최대 속도를 0.6·0.8 m/s로 지정합니다. launch를 직접 실행하면
별도 지정이 없는 한 system.yaml의 0.5·1.0 m/s를 사용합니다.

과거 시뮬 실행, 정답 발행기, 독립 CV 노드는 이전 통합 커밋 `e9abfe2`에서
확인할 수 있습니다. `profile:=sim`과 `road_source:=cv`는 현재 지원하지 않습니다.
모델의 도로 마스크가 유효하지 않을 때 사용하는 내부 CV 처리는 실차 투영을 공유합니다.
이전 빌드의 실행 파일이나 설정이 남지 않도록 새 작업 폴더에서 빌드하세요.

## 아키텍처

```text
카메라 -> amet_perception -> /amet/perception/planning_lane
                                      |
/odom --------------------------------+
                                      v
                       amet_planning_control -> /cmd_vel
```

실차 명령 토픽은 `/cmd_vel`입니다. 기본 실행은 주행을 차단합니다.
기존 대회 방식인 `source ./run.sh`는 환경변수를 읽습니다.
[당시 실행 기록](docs/vehicle-run-commands.md)의 주행 허용 예제에 유의하세요.

## Docker로 빠르게 시작하기

```bash
./scripts/bootstrap.sh
docker compose build dev
docker compose run --rm dev ./scripts/check.sh --full
docker compose up dev
```

기본 Compose 명령은 mock 프로필을 실행합니다. 개발 셸을 열려면 다음 명령을
사용합니다.

```bash
docker compose run --rm dev bash
```

선택 사항인 ML 프로필은 모든 팀원의 PC에서 실행할 수 있도록 기본적으로 CPU용
ONNX Runtime을 사용합니다. GPU가 필요할 때는 호스트 환경과 호환되는 런타임을
명시적으로 선택합니다.

```bash
AMET_ONNXRUNTIME_PACKAGE=onnxruntime-gpu docker compose build ml
docker compose --profile ml run --rm --gpus all ml
```

## 네이티브 ROS 2 Jazzy 환경

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
./run.sh mock
```

## 기록을 다시 분석할 때

- 실차 영상과 주행 세션은 [실차 기록 목록](docs/vehicle-bag-inventory.md)을 참고하세요.
  [실차 수집 도구](tools/perception/vehicle_logging)는 카메라 자세를 명령할 수 있습니다.
- 시뮬 bag의 정답 토픽을 읽는 [라벨 생성 도구](tools/perception/dataset/generate_labels.py)와
  [도로 라벨 생성 도구](tools/perception/dataset/generate_road_labels.py)는 오프라인 분석용입니다.
  [시뮬 데이터 안내](tools/perception/sim/README.md)에 원본 코드와 경로가 있습니다.
- 세션을 구별할 때는 백업의 `data/sessions.csv`에서 `profile` 열을 확인하세요.
  시뮬 세션도 기록된 경로가 있으면 `./run.sh replay`로 검토할 수 있습니다.

## 설계 문서와 대회 당시 기록

아래 문서에는 대회 당시의 Codespace, 실차 환경과 실험 절차가 포함돼 있습니다.
현재 실행 명령과 주행 허용 조건은 이 README의 실행 모드를 기준으로 확인하세요.

- [아키텍처](docs/architecture.md)
- [인터페이스](docs/interfaces.md)
- [개발 지침](docs/development.md)
- [인지 파트 개발 지침](docs/perception-workflow.md)
- [인지 학습 파이프라인 입문](docs/perception-primer.md) — 학습 모델이 처음이라면
- [S2 수집 실증 runbook](docs/perception-s2-runbook.md) — 대회 당시 시뮬 수집 기록
- [Binary Road Sem runbook](docs/perception-road-sem-runbook.md) — 자동라벨·학습·shadow·sim2real
- [race-seunghyun final handoff](docs/race-seunghyun-handoff.md) — 최종 실차 코드·검증·rollback 요약
- [Planning/control runbook](docs/planning-control-runbook.md) — PP·회피·속도계획·실차 시험 절차
- [시뮬레이터 및 실차 운영 지침](docs/operations.md)
