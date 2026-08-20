# AMET Autonomous Driving Stack

AMET is a ROS 2 Jazzy workspace for the Autonomous Driving Mobility Expo
competition. The repository keeps the competition-facing interfaces stable while
allowing perception, planning, and control implementations to evolve independently.

## Architecture

```text
official sensors -> amet_perception -> /amet/perception/state
                                      -> amet_planning
                                      -> /amet/planning/cmd_vel
                                      -> amet_control -> /cmd_vel
```

Only `amet_control` publishes the official `/cmd_vel` command. Motion is disabled
by default, including in the simulator and vehicle profiles.

## Quick start with Docker

```bash
./scripts/bootstrap.sh
docker compose build dev
docker compose run --rm dev ./scripts/check.sh --full
docker compose up dev
```

The default compose command starts the mock profile. To open a development shell:

```bash
docker compose run --rm dev bash
```

The optional ML profile uses CPU ONNX Runtime by default so it works on every
developer machine. Select a host-compatible GPU runtime explicitly when needed:

```bash
AMET_ONNXRUNTIME_PACKAGE=onnxruntime-gpu docker compose build ml
docker compose --profile ml run --rm --gpus all ml
```

## Native ROS 2 Jazzy

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
ROS_DOMAIN_ID=42 ros2 launch amet_bringup amet.launch.py profile:=mock
```

For simulator or vehicle use, keep `enable_motion:=false` until the complete
pipeline has been checked:

```bash
AMET_PROFILE=sim AMET_ENABLE_MOTION=false ./run.sh
```

## 카메라 영상 수집

`tools/perception/data_collection/collect_video.py`는 `/camera/image_raw/compressed`
ROS 2 토픽([interfaces](docs/interfaces.md) 참고)을 구독해 raw 프레임을 받아 mp4
영상으로 저장하는 도구다. 스크립트를 실행하면 바로 녹화가 시작되며, 종료하려면
`Ctrl+C`를 누른다.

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
python tools/perception/data_collection/collect_video.py
```

카메라 토픽(`CAMERA_TOPIC`), 저장 폴더(`OUTPUT_DIR`), 수집 FPS(`FPS`)는
스크립트 상단의 설정 값을 수정해서 바꿀 수 있다.

수집된 mp4는 파일명에 수집 시각이 포함되어(`collected_video_YYYYMMDD_HHMMSS.mp4`)
여러 사람이 같은 폴더에 저장해도 덮어쓰지 않는다. 저장 위치는 팀 공유 폴더
(`Z:\AIM_2026\대회\2026 자율주행 해커톤 경진대회 (AMET)`)이며, Git에는 커밋하지
않는다 (`.gitignore`의 `*.mp4`, `collected_data/` 규칙 참고).

수집이 끝나면(Ctrl+C 종료 포함) `docs/perception-workflow.md`의 데이터 수집
컨벤션에 따라 `datasets/manifest.yaml`에 수집본 메타데이터(ID, 시각, 수집자,
Git commit, 저장 경로, FPS, 프레임 수 등)가 자동으로 기록된다. `scenario`와
`environment` 항목은 자동으로 채울 수 없어 `TODO` 상태로 남으므로, 수집 후
직접 채워 넣어야 한다.

## Team workflows

Perception responsibilities, dataset handling, labeling, backend layout, and
model comparison rules are maintained in the
[perception workflow](docs/perception-workflow.md). The organizer-provided
Codespace is validation-only: do not edit source or run Git pull/push there.

See [architecture](docs/architecture.md), [interfaces](docs/interfaces.md),
[development](docs/development.md), [perception workflow](docs/perception-workflow.md),
and [operations](docs/operations.md) for the team workflow and deployment
contract.
