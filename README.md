# AMET 자율주행 스택

AMET는 자율주행 모빌리티 엑스포 대회를 위한 ROS 2 Jazzy 워크스페이스입니다.
대회 환경과 연결되는 외부 인터페이스는 안정적으로 유지하고, 인지·판단·제어 구현은
각 파트가 독립적으로 발전시킬 수 있도록 구성합니다.

## 아키텍처

```text
route.json + /sim_truth_publisher/vehicle_pose
                    |
/odom + /obstacles -+
                    v
        amet_planning_control -> /cmd_vel
```

주최 측 공식 제어 토픽인 `/cmd_vel`은 `amet_planning_control`만 발행합니다. 시뮬레이터와
실차 프로필을 포함한 모든 환경에서 차량 동작은 기본적으로 비활성화되어 있습니다.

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
AMET_PROFILE=sim AMET_ENABLE_MOTION=false ./run.sh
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

## 팀 개발 절차

인지 파트의 역할 분담, 데이터 관리, 라벨링, 디렉터리 구성 및 모델 비교 기준은
[인지 파트 개발 지침](docs/perception-workflow.md)에 정리되어 있습니다. 주최 측에서
제공한 Codespace에는 팀 저장소를 클론하여 시뮬레이터 검증을 진행할 수 있습니다.
대회 전에는 작은 수정도 Codespace에서 바로 반영할 수 있지만, 검증 후 즉시 커밋하고
push하여 Codespace에만 존재하는 변경 사항을 남기지 않습니다.

팀 개발 및 배포 규칙은 다음 문서를 참고합니다.

- [아키텍처](docs/architecture.md)
- [인터페이스](docs/interfaces.md)
- [개발 지침](docs/development.md)
- [인지 파트 개발 지침](docs/perception-workflow.md)
- [인지 학습 파이프라인 입문](docs/perception-primer.md) — 학습 모델이 처음이라면
- [S2 수집 실증 runbook](docs/perception-s2-runbook.md) — 시뮬에서 처음 돌릴 때
- [Binary Road Sem runbook](docs/perception-road-sem-runbook.md) — 자동라벨·학습·shadow·sim2real
- [시뮬레이터 및 실차 운영 지침](docs/operations.md)

## 차선 검출 코드

source /opt/ros/jazzy/setup.bash

colcon build --symlink-install \
 --packages-up-to amet_perception

source /opt/ros/jazzy/setup.bash
source ~/physicar_ws/install/setup.bash

python3 -m amet_perception.opencv.bev

## 전역 경로 추종 코드

시뮬레이터의 map pose 발행 노드를 먼저 실행해 계속 띄워둡니다.

```bash
cd ~/physicar_ws/2026-AMET
source install/setup.bash
ros2 run amet_perception sim_truth_publisher \
  --ros-args --params-file config/system.yaml
```

다른 터미널에서 `amet_planning_control`을 실행합니다. 제어기는
`route.json`의 월드 중심선을 최신 pose 기준 `base_link` 경로로 바꿔
평상시에는 전역 경로를 직접 추종합니다. LiDAR의 `/obstacles`에 장애물이
하나 이상 들어올 때만 로컬 후보 경로를 생성하며, 이때의 속도와 LD는
`config/system.yaml`의 `local_planner` 섹션을 사용합니다. 카메라 planning
result 토픽은 구독하지 않습니다.

`./run.sh`로 실행하면 기존 BEV 웹 GUI도 함께 시작됩니다. GUI의 노란 선은
카메라 검출 결과가 아니라 `/amet/planning/debug_markers`의
`01_reference_global` 경로이며, 시뮬 pose와 `route.json`으로 계산된 전역
중심선입니다. 자홍색 `X`는 현재 제어 주기에 실제 사용한 LD waypoint입니다.
좌측 상단에는 현재 활성 주행 모드와 인덱스가 작게 표시됩니다.
PhysiCar의 MYAPP(`/myapp/`, 기본 포트 5000)에서 확인할 수 있습니다.

주행 파라미터는 `config/system.yaml`의 `driving_modes`에서 모드별로 조정합니다.
전방 `driving_mode_selection.preview_distance_m` 구간의 최대 헤딩 변화가 10도
이상 85도 미만이거나 100도 이상이면 `s_curve(1)`, 85도 이상 100도 미만이면
좌회전은 `corner(2)`입니다. 같은 각도 구간의 우회전은 `s_curve(1)`로
처리합니다. 10도 미만은 `straight(0)`이며, LiDAR 장애물이 활성 영역에
들어오면 `obstacle(3)`이 우선합니다.
각 모드는 독립적인 `speed_mps`와 `lookahead_m`를 사용합니다.

```bash
source /opt/ros/jazzy/setup.bash

colcon build --symlink-install \
 --packages-up-to amet_planning_control

source /opt/ros/jazzy/setup.bash
source ~/physicar_ws/install/setup.bash

ros2 run amet_planning_control control_node \
 --ros-args \
 --params-file config/system.yaml
```
