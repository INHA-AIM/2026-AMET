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

## Team workflows

Perception responsibilities, dataset handling, labeling, backend layout, and
model comparison rules are maintained in the
[perception workflow](docs/perception-workflow.md). The organizer-provided
Codespace is validation-only: do not edit source or run Git pull/push there.

See [architecture](docs/architecture.md), [interfaces](docs/interfaces.md),
[development](docs/development.md), [perception workflow](docs/perception-workflow.md),
and [operations](docs/operations.md) for the team workflow and deployment
contract.
