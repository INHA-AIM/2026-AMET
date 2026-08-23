# 인지팀 개발 및 데이터 워크플로

이 문서는 현재 인지팀의 작업 책임과 병렬 개발 규칙을 정리한다. 역할은
영구적인 코드 소유권이 아니며, 기법과 일정이 바뀌면 팀 합의로 조정한다.

## 현재 역할

| 담당 | 현재 책임 | 주요 산출물 |
|---|---|---|
| 장원정 | 시뮬레이터 데이터 수집 | 원본 ROS 메시지 기록, 수집 메타데이터, dataset ID |
| 장원태 | OpenCV 기반 차로 인지 | 차로, 중앙 노란 점선, 외곽 흰 경계선 검출 backend와 테스트 |
| 안승현 | 학습 기반 인지 조사와 데이터 가공 | 후보 논문·공식 구현 검증, 학습 형식 변환, 모델 학습·비교 기준 |

논문 및 공식 구현은 개인 연구 환경에서 조사한다. 팀이 재현하는 데 필요한
결론, 설정, 변환 코드와 실행 방법만 이 저장소에 독립적으로 정리한다.

## 디렉토리 규칙

인지 관련 구현은 다음 경계를 따른다. 폴더는 해당 작업의 첫 구현과 함께
추가하며, 비어 있는 디렉토리만 미리 만들지 않는다.

```text
src/amet_perception/amet_perception/
  perception_node.py            # 공통 ROS 입출력과 PerceptionState 변환
  backends/
    base.py                      # backend 공통 계약
    opencv/                      # OpenCV 차로·경계선 인지
    learned/<candidate>/         # 학습 모델별 runtime adapter
  postprocess/                   # 기법에 독립적인 후처리

tools/perception/
  data_collection/              # rosbag 기록과 수집 검증
  dataset/                      # 추출, 라벨 변환, split 생성과 검사
  training/<candidate>/         # 후보별 학습·export 진입점
  benchmark/                    # 공통 정확도·지연시간 평가

config/perception/              # backend별 파라미터

data/                           # 데이터 관련은 전부 여기 (규칙: data/README.md)
  manifest.yaml                 #   목록(장부) — 이것만 추적한다
  fixtures/perception/          #   작고 재배포 가능한 회귀 테스트 fixture (커밋 대상)
  sessions/<날짜_시각_태그>/     #   녹화 bag + meta.json + 그 세션의 자동 라벨 dataset/  (제외)
  captures/                     #   collect_video.py / collect_frames.py 산출          (제외)
  training/<이름>/               #   여러 세션을 합치고 필터링한 학습 세트                (제외)
  exports/                      #   로컬 PC 로 내보낼 압축 파일                        (제외)

models/
  manifest.yaml                # 모델 버전, 형식, checksum과 artifact 식별자
  object_detection/            # 팀 개발에 선택한 best.pt와 배포 변환본
```

**데이터 경로 규칙 — `data/` 하나만 쓴다.** 예전에는 `collected_data/`, `~/amet_sessions`,
`datasets/`, `test_data/` 가 흩어져 있었다(2026-08-22 통합). 도구들의 기본 출력은 모두 `data/`
아래이고, 무엇을 추적하고 무엇을 제외하는지는 `data/README.md` 가 설명한다. 추적하는 것은
**목록(`data/manifest.yaml`)**, **규칙(README)**, **작은 테스트 fixture(`data/fixtures/`)** 뿐이다.

학습 단계(분할·증강·평가)는 [perception-training-runbook.md](./perception-training-runbook.md)
가 담당한다. 학습은 로컬 PC 에서 하고, 진입점은 `tools/perception/training/<candidate>/` 에 둔다.

`generate_labels.py` / `collect_*.py` 는 실행할 때마다 `data/manifest.yaml` 에 한 줄을
추가한다. 추적 파일이므로 **실행 직후 커밋**한다 — 안 하면 다음 사람의 `git pull --rebase`
가 막힌다. 동시 수집 충돌은 `.gitattributes` 의 `merge=union` 이 흡수한다.

`perception_node.py`는 센서 구독과 `/amet/perception/state` 발행을 담당하고,
OpenCV 및 학습 모델의 세부 출력은 backend 내부에 둔다. tensor, mask, 특정
프레임워크 타입을 `PerceptionState`에 추가하지 않는다.

`amet_msgs`, `perception_node.py`, 공통 launch, `package.xml`, 공통 profile은
인지팀 공유 지점이다. 수정 전 팀 채널에 알리고 한 사람이 통합한다.

## 데이터 수집과 버전 관리

수집 단계에서는 이미지로 재인코딩하거나 라벨 형식으로 변환하지 않고 센서
메시지를 rosbag으로 보존한다. 최소 수집 대상은 다음과 같다.

- `/camera/image_raw/compressed`
- `/scan` 및 `/scan_filtered`
- `/odom`과 `/imu`
- 사용 가능한 시뮬레이터 ground truth와 `/clock`

각 수집본에는 dataset ID, 날짜, 시나리오·맵, 환경 조건, 토픽과 QoS, 수집
시점의 Git commit을 기록한다. bag, 이미지, 라벨과 전체 학습 실행은 Git에서 제외한다.
팀 개발에 선택한 소형 `best.pt`와 배포 변환본만 `models/`에 커밋하고 manifest에 기록한다.

데이터 split은 연속 프레임을 무작위로 섞지 않고 주행 또는 시나리오 단위로
나눈다. 같은 구간의 인접 프레임이 train과 test에 동시에 들어가는 누수를
막기 위함이다.

## 공동 라벨링과 모델 선정 순서

1. 먼저 인지 대상의 우선순위와 클래스·annotation 규칙을 합의한다.
2. 소량의 대표 데이터를 세 명이 함께 pilot 라벨링한다.
3. pilot 결과를 학습·시각화하여 빠진 클래스와 애매한 경계 규칙을 수정한다.
4. annotation 규칙을 고정하고 Roboflow에서 전체 데이터를 분담해 라벨링한다.
5. dataset version과 시나리오 단위 train/validation/test split을 확정한다.
6. 우선순위에 따라 후보 모델을 담당자별로 나누어 동일 데이터로 학습한다.
7. OpenCV baseline과 학습 모델을 같은 test split 및 rosbag으로 평가한다.
8. 선택된 backend를 먼저 `sim` profile에 연결하고 검증 후 vehicle 적용을
   결정한다.

Roboflow project credential과 API key는 Git에 저장하지 않는다. export한 이미지,
라벨과 dataset archive도 artifact 저장소에서 관리하고 Git에는 dataset version과
변환 규칙만 기록한다.

전체 라벨링부터 시작하지 않는 이유는 annotation 규칙이 바뀌었을 때 대규모
재작업이 발생하기 때문이다. pilot 데이터가 실제 학습과 평가 코드까지 한 번
통과한 후 본 라벨링을 시작한다.

## 공통 비교 기준

- 차로, 중앙 노란 점선, 외곽 흰 경계선 등 대상별 정확도
- 프레임 간 출력 안정성과 누락·오검출 장면
- 동일 입력 해상도에서의 latency, FPS와 메모리 사용량
- 목표 실행 장치 및 ROS 2 runtime 이식 가능성
- ONNX 등 배포 형식으로의 export 가능 여부
- 필요한 라벨 수, 가공 비용과 유지보수 난이도

비교 결과에는 dataset version, model artifact version, Git commit, 실행 환경과
파라미터를 함께 기록한다. 정확도가 높더라도 목표 장치에서 요구 주기를
만족하지 못하는 모델은 최종 후보로 선택하지 않는다.

## Git 작업 규칙

- 데이터 수집·검사 도구처럼 독립적이고 기본 실행을 깨지 않는 작은 변경은
  `main`에 직접 반영한다.
- OpenCV와 후보 학습 모델은 서로 다른 접근을 실험하므로
  `exp/perception-opencv`, `exp/perception-<candidate>`와 같은 짧은 브랜치를
  사용한다.
- 개인별 장기 브랜치를 만들지 않으며, 공통 계약을 먼저 `main`에 반영한 뒤
  각 backend를 개발한다.
- 미완성 backend를 `main`에 합칠 때는 기본값에서 비활성화하고 mock, sim,
  vehicle의 기존 실행을 깨뜨리지 않아야 한다.

## 사용 가능한 토픽

`physicar_bringup/launch/sim.launch.py` 헤더가 **실차·시뮬 공통(topic parity)** 으로 명시한 것:

```text
/speed  /steering  /camera/pan  /camera/tilt  /audio
/imu  /camera/image_raw/compressed  /scan  /scan_filtered  /odom  /clock
/joint_states  /battery_state  /servo/commands
```

인지가 쓰는 것과 주의점:

| 토픽 | 방향 | 비고 |
|---|---|---|
| `/camera/image_raw/compressed` | 입력 | 480×360, **15 fps 고정**. decode 는 한 번만 한다 |
| `/joint_states` | 입력 | `camera_pan_joint`·`camera_tilt_joint` 의 **실제 각도**. 시뮬은 gz `JointStatePublisher` 가 발행 |
| `/scan_filtered` | 입력 | best-effort sensor QoS. 콘 range 용 |
| `/odom` | 입력 | LiDAR+IMU EKF 융합. teleport 후 offset 이 남을 수 있다 |
| `/camera/tilt`, `/camera/pan` | **출력 전용** | 시뮬 bridge 가 `std_msgs/Float64]gz.msgs.Double` 로 ROS→gz 단방향이라 **echo 로 현재 각도를 읽을 수 없다** |

`/sim/api/*` 는 시뮬 전용이라 실차에 없다. 데이터 수집·라벨 생성에만 쓰고 주행 경로에는 넣지 않는다.

## 카메라 자세 고정

카메라가 pan-tilt 서보 위에 있어 외참이 고정이 아니다. 월드 리셋이나 차량 재배치 후 서보가
0 으로 돌아갈 수 있고, 명령 토픽이 fire-and-forget 이라 아무도 재지령하지 않으면 그대로 남는다.
규정의 stateless 요건과 충돌하고, 라벨·추론 기하가 전부 어긋난다.

`camera_pose_hold` 노드가 주기적으로 재지령하고 `/joint_states` 로 검증한다.

```bash
ros2 run amet_perception camera_pose_hold --ros-args --params-file config/sim/system.yaml
```

정합 상태는 `~/locked`(`std_msgs/Bool`)로 발행된다. **수집과 추론은 이 값이 true 일 때만 진행한다.**

### 한 줄 지령으로 충분한 경우

서보는 한 번 지령하면 그 자리를 유지한다. 그래서 잠깐 화면만 보려면 이걸로 충분하다.

```bash
ros2 topic pub --once /camera/tilt std_msgs/msg/Float64 "{data: -0.2618}"   # 15deg 아래
```

노드를 쓰는 이유는 재지령보다 **검증과 게이트**에 있다.

| 상황 | `--once` | `camera_pose_hold` |
|---|---|---|
| 눈으로 화면 확인 | 충분 | 과함 |
| 첫 메시지 유실 | **모르고 지나감** — 구독자 발견 전에 보낸 첫 메시지는 유실될 수 있다 | `/joint_states` 로 확인해 재지령 |
| 월드 리셋 / respawn | 0 으로 돌아간 걸 모름 | 자동 복구 + 경고 |
| 수집 세션 | **각도가 틀어져도 그대로 기록됨** | `locked` 가 false 면 녹화 거부 |
| 실차 경기 | 시작 시 1회로 충분할 수 있음 | 재배치·재시작에도 stateless 보장 |

한 시간짜리 수집이 각도 하나 때문에 통째로 못 쓰게 되는 걸 막는 게 이 노드의 값이다.
데이터 수집과 경기 실행에는 노드를 쓰고, 임시 확인에는 `--once` 를 쓴다.

> **주의:** 이 노드는 pan/tilt 를 계속 재지령하므로 **서보의 단독 소유자**다. 나중에 PRESTART
> 에서 pan 을 돌렸다가 DRIVING 에서 되돌리는 식으로 각도를 바꾸려면, 다른 노드가 따로
> publish 하지 말고 이 노드의 목표값을 파라미터로 바꿔야 한다.

부호는 가정하지 않고 첫 지령 후 실측으로 판별한다 — 토픽 규약("+ 가 위쪽"), URDF 축(`0 1 0`),
시뮬 SDF 축(`0 -1 0`)이 서로 어긋나기 때문이다.

**2026-08-20 시뮬 실측 결과: `tilt_joint_sign = +1`** (명령 `-15.0deg` → joint `-14.2deg`).
`config/sim/system.yaml` 에 고정했다. 투영 코드에서 URDF 규약(+ 가 아래)으로 쓰려면
`t_urdf = -joint_value` 로 뒤집는다.

> **실차에서 반드시 다시 측정한다.** 시뮬 SDF 축(`0 -1 0`)과 URDF 축(`0 1 0`)이 반대라
> 실차의 부호가 뒤집힐 수 있다. `config/vehicle/system.yaml` 은 `0.0`(자동 판별)로 두었다.

서보는 지령보다 약 0.8deg 덜 움직인다(-15.0 지령 → -14.2 정착). 투영·BEV 는 목표가 아니라
`/joint_states` 실측값을 쓰므로 정확도에는 영향이 없고, `tolerance_deg` 만 2.0 으로 두어
flapping 을 막았다.

순수 로직은 `amet_perception/camera_geometry.py` 에 있고 ROS 없이 테스트된다.

## 수집 세션 (S2)

자동 라벨을 만들려면 사진 한 장마다 **그때의** 카메라 각도·차량 pose·물체 pose 가 필요하다.
`collect_frames.py` 는 사진만 남기므로 bag 으로 묶는다.

콘·차량 pose 는 `/sim/api/*` HTTP 로만 나와 bag 에 안 들어간다. `sim_truth_publisher` 가
폴링해서 토픽으로 재발행하면 카메라·`/joint_states` 와 같은 시계에 기록된다.

```bash
# 터미널 1
ros2 run amet_perception camera_pose_hold --ros-args --params-file config/sim/system.yaml
# 터미널 2
ros2 run amet_perception sim_truth_publisher --ros-args --params-file config/sim/system.yaml
# 터미널 3
SCENARIO="콘 6개 예선배치, 시계방향 1랩" ./tools/perception/data_collection/record_session.sh
```

`record_session.sh` 가 하는 일:

- 필수 토픽이 없으면 **녹화 거부**
- `/camera_pose_hold/locked` 가 true 가 아니면 **녹화 거부** — 각도가 틀어진 채 모은 데이터는
  라벨이 전부 어긋난다
- 세션마다 `meta.json` 자동 기록 (git SHA, **world_id**, 카메라 각도, 시나리오)
- `topics.txt` 로 기록 토픽 목록 보존

재생은 `ros2 bag play <세션>/bag --clock`. **투영 코드를 고쳐도 재수집 없이 라벨만 다시 만든다.**

수집 결과가 라벨 생성에 쓸 수 있는지는 `check_bag.py` 로 검사한다. 필수 토픽 존재, 카메라와
pose 의 **시계 정합**, 프레임-pose 매칭 간격을 본다.

```bash
python3 tools/perception/data_collection/check_bag.py <세션>/bag
```

> 시뮬에서 처음 돌린다면 [S2 실증 runbook](./perception-s2-runbook.md) 을 따른다.
> 개발 환경에 ROS 2 가 없어 확인하지 못한 가정(echo 출력 형식, 폴링률, 시계 정합)이
> runbook §4 에 정리돼 있고, 각각 확인 명령과 실패 시 조치가 있다.

`sim_truth_publisher` 는 **시뮬 전용**이다. 실차에는 `/sim/api` 가 없어 `config/vehicle/system.yaml`
에 넣지 않았다.

## 인지 1차 개발 단계

| 단계 | 내용 | 산출물 | 상태 |
|---|---|---|---|
| S0 | 월드 정답 기하 확보 | `config/world/<world_id>/` | **완료** |
| S1 | 카메라 자세 고정·검증 | `camera_pose_hold`, `camera_geometry` | **완료** |
| S2 | 자세·pose 동기 수집 | `sim_truth_publisher`, `record_session.sh` | **완료** |
| S3 | 투영 기반 자동 라벨 생성 | `tools/perception/dataset/` | |
| S4 | 오버레이 육안 검증 (경계 오차 ≤ 5 px) | 검증 리포트 | |
| S5 | 후보 학습·비교 | `tools/perception/training/<candidate>/` | |

S2 부터는 프레임마다 **같은 시각의** 카메라 각도·차량 pose·물체 pose 가 함께 기록되어야 한다.
콘은 `movable: true` 라 주행 중 밀릴 수 있어서, 시작 시점 스냅샷을 재사용하면 충돌 이후
프레임의 라벨이 전부 틀어진다.
