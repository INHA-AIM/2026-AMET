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
| `./run.sh sim` | 외부 PhysiCar Gazebo와 브리지 필요. 대회 서비스 종료 후 미검증 |
| `./run.sh vehicle` | 실차 환경에서 주행 차단 상태로 실행. 카메라 자세 명령은 발행 가능 |
| `./run.sh vehicle --enable-motion` | 실차 주행 허용. 대회 설정상 초록 신호가 없어도 40초 후 출발 가능 |

실차는 반납되어 현재 코드의 물리 동작을 검증하지 못했습니다. 배포 전 모델과
센서 보정, 정지 장치, 신호 대기 조건을 다시 검증하세요. `AMET_START_TIMEOUT=-1`은
초록 신호까지 기다립니다. 실차 인지는 Ultralytics와 NCNN 런타임도 필요합니다.

`src/amet_bringup`에서 환경을 선택하고 인지와 계획·제어 패키지는 공통으로 사용합니다.
실차의 시맨틱 카메라 보정은 `config/system.yaml`의 15.6°, 시뮬레이션은
`config/sim/road_sem.yaml`과 BEV 기본값 17°를 사용합니다. 카메라 자세 명령 15°와
영상 투영에 쓰는 유효각은 구분합니다. 구형 실차 CV 경로는 기존 21°를 유지합니다.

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
ROS_DOMAIN_ID=42 ros2 launch amet_bringup amet.launch.py enable_motion:=false
```

시뮬레이터나 실차에서 실행할 때도 전체 파이프라인 검증이 끝나기 전까지
`enable_motion:=false`를 유지합니다.

```bash
./run.sh sim
```

## 카메라 데이터 수집

`tools/perception/data_collection/`에는 `/camera/image_raw/compressed` ROS 2
토픽([interfaces](docs/interfaces.md) 참고)을 구독해 raw 프레임을 저장하는 도구가
두 가지 있다. 스크립트를 실행하면 바로 수집이 시작되며, 종료하려면 `Ctrl+C`를
누른다.

- `collect_video.py` — 프레임을 mp4 영상 한 파일로 저장. 훑어보기/기록용으로 가볍다.
- `collect_frames.py` — 프레임을 개별 이미지 파일로 저장(원본 압축 바이트를
  디코드·재인코딩 없이 그대로 기록해 mp4 대비 화질 손실이 없다). 라벨링 등
  프레임 단위 정밀도가 필요할 때 사용.

ROS 2 노드이므로 실행 전에 ROS 2 환경이 sourced 되어 있어야 한다
(`source /opt/ros/jazzy/setup.bash`, 필요 시 워크스페이스 `install/setup.bash`도).
`rclpy`, `sensor_msgs`는 pip 패키지가 아니라 ROS 2 설치에 포함되어 있다.

설치 (pip 의존성만):

```bash
pip install -r tools/perception/data_collection/requirements.txt
```

실행:

```bash
source /opt/ros/jazzy/setup.bash
python tools/perception/data_collection/collect_video.py    # mp4로 저장
python tools/perception/data_collection/collect_frames.py   # 개별 이미지로 저장
```

카메라 토픽(`CAMERA_TOPIC`), 저장 폴더(`OUTPUT_DIR`), 수집 FPS(`FPS`)는 각
스크립트 상단의 설정 값을 수정해서 바꿀 수 있다.

수집 결과물은 파일/폴더명에 수집 시각이 포함되어 여러 사람이 같은 폴더에
저장해도 덮어쓰지 않는다. 저장 위치는 레포 안의 `data/captures/` 이며 Git에는
커밋하지 않는다. **데이터가 저장되는 곳은 `data/` 하나뿐이고**, 하위 폴더의 역할과
로컬 PC로 내보내는 방법은 [`data/README.md`](data/README.md)에 정리돼 있다.

```text
data/captures/
  collected_video_YYYYMMDD_HHMMSS.mp4       # collect_video.py 실행마다 1개
  frames/
    collected_frames_YYYYMMDD_HHMMSS/       # collect_frames.py 실행마다 폴더 1개
      frame_000001.jpg
      frame_000002.jpg
      ...
```

수집이 끝나면(Ctrl+C 종료 포함) `docs/perception-workflow.md`의 데이터 수집
컨벤션에 따라 `data/manifest.yaml`에 수집본 메타데이터(ID, 시각, 수집자,
Git commit, 저장 경로, FPS, 프레임 수 등)가 자동으로 기록된다. `scenario`와
`environment` 항목은 `collect_*.py` 에서는 자동으로 채울 수 없어 `TODO` 로 남으므로 직접
채워 넣는다(세션 녹화 → `generate_labels.py` 경로는 `meta.json` 에서 자동으로 채운다).
**이 파일은 Git 추적 대상이라 수집 직후 커밋해야** 다음 사람의 `git pull` 이 막히지 않는다. 두 스크립트 모두 이 등록 로직을
`tools/perception/data_collection/dataset_manifest.py` 공용 모듈로 공유한다.

### 자동 라벨용 동기 수집 (S2)

위 프레임 덤프는 **사진만** 남긴다. 라벨을 손으로 찍지 않고 투영으로 자동 생성하려면
사진마다 **그때의** 카메라 각도·차량 pose·물체 pose 가 같이 있어야 한다. 그래서 bag 으로
묶는 경로를 따로 둔다.

```bash
# 터미널 1·2·3
ros2 run amet_perception camera_pose_hold    --ros-args --params-file config/system.yaml
ros2 run amet_perception sim_truth_publisher --ros-args --params-file config/system.yaml
SCENARIO="설명" ./tools/perception/data_collection/record_session.sh
```

수집한 bag 이 라벨 생성에 쓸 수 있는 상태인지 검사:

```bash
python3 tools/perception/data_collection/check_bag.py <세션>/bag
```

> **시뮬에서 처음 돌린다면 [S2 실증 runbook](docs/perception-s2-runbook.md) 을 먼저 읽으세요.**
> 이 파이프라인은 ROS 2 와 시뮬레이터가 없는 환경에서 작성돼서, `ros2 topic echo` 의 출력
> 형식과 20 Hz HTTP 폴링 유지 여부 등 **실측으로만 확인되는 가정**이 남아 있습니다.
> runbook 의 §4 에 확인 명령과 보고 양식이 있습니다.

### 투영 기반 자동 라벨 생성 (S3)

`check_bag.py` 를 통과한 bag 하나를 YOLO 학습용 `images/`+`labels/` 로 변환한다. 프레임마다
가장 가까운 시각의 차량 pose·카메라 각도·물체 pose 를 찾아 물체의 3D 바운딩박스를 이미지에
투영해서 라벨을 계산한다 — 사람이 손으로 박스를 그리지 않는다.

```bash
python3 tools/perception/dataset/generate_labels.py <세션 디렉터리>
```

기본적으로 `<세션>/dataset/images/`, `<세션>/dataset/labels/`, `classes.txt` 를 만든다.
매칭 간격이 `--max-gap-ms`(기본 100ms)를 넘는 프레임은 라벨 위치 오차가 커서 건너뛴다.

**알려진 가정 (아직 눈으로 검증 안 됨, S4 대상)**: pan 은 항상 0 으로 가정, 물체 pose 의
`z` 를 물체 중심으로 가정(콘은 실측 확인, 다른 물체는 다를 수 있음). 투영 좌표계 변환
자체는 `tools/perception/dataset/test_camera_projection.py` 로 유닛 테스트돼 있다.

## 설계 문서와 대회 당시 기록

아래 문서에는 대회 당시의 Codespace, 실차 환경과 실험 절차가 포함돼 있습니다.
현재 실행 명령과 주행 허용 조건은 이 README의 실행 모드를 기준으로 확인하세요.

- [아키텍처](docs/architecture.md)
- [인터페이스](docs/interfaces.md)
- [개발 지침](docs/development.md)
- [인지 파트 개발 지침](docs/perception-workflow.md)
- [인지 학습 파이프라인 입문](docs/perception-primer.md) — 학습 모델이 처음이라면
- [S2 수집 실증 runbook](docs/perception-s2-runbook.md) — 시뮬에서 처음 돌릴 때
- [Binary Road Sem runbook](docs/perception-road-sem-runbook.md) — 자동라벨·학습·shadow·sim2real
- [race-seunghyun final handoff](docs/race-seunghyun-handoff.md) — 최종 실차 코드·검증·rollback 요약
- [Planning/control runbook](docs/planning-control-runbook.md) — PP·회피·속도계획·실차 시험 절차
- [시뮬레이터 및 실차 운영 지침](docs/operations.md)

## 차선 검출 코드

source /opt/ros/jazzy/setup.bash

colcon build --symlink-install \
 --packages-up-to amet_perception

source /opt/ros/jazzy/setup.bash
source ~/physicar_ws/install/setup.bash

python3 -m amet_perception.opencv.bev

## 전역 경로 추종 코드

source /opt/ros/jazzy/setup.bash

colcon build --symlink-install \
 --packages-up-to amet_planning_control

source /opt/ros/jazzy/setup.bash
source ~/physicar_ws/install/setup.bash

ros2 run amet_planning_control control_node \
 --ros-args \
 --params-file config/system.yaml
