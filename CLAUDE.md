# CLAUDE.md

2026 AMET 자율주행 해커톤 (INHA-AIM 팀 A.I.M, 팀 번호 9) 코드베이스.
대회는 **2026-08-25~27**, 주행 평가는 08-27.

## 지금 할 일

**S2 수집 파이프라인 실증.** 절차와 확인 항목은 [`docs/perception-s2-runbook.md`](docs/perception-s2-runbook.md)
에 있다. 이 파이프라인은 ROS 2·시뮬레이터가 없는 환경에서 작성돼서 **실측으로만 확인되는
가정 U1~U4** 가 남아 있다. runbook §4 의 확인 명령을 실행하고 §5 양식으로 결과를 남긴다.

가장 중요한 건 **U3 시계 정합**이다. 카메라 프레임과 차량 pose 가 다른 시계로 stamp 되면
둘을 짝지을 수 없어 자동 라벨이 통째로 무의미해진다. 여기서 실패하면 S3(자동 라벨 생성)를
시작하면 안 된다.

```bash
./tools/perception/data_collection/verify_s2.sh    # U1~U4 자동 점검
```

## 다시 유도하면 안 되는 사실

아래는 코드·공식 문서에서 확인한 값이다. **추측으로 다시 계산하지 말 것.** 근거가 필요하면
괄호 안 파일을 본다.

### 월드

| | world_id | 용도 |
|---|---|---|
| **대회** | `71e69ee938032295503bfed557fde18c` (`display: "AMET 2026"`) | 이것만 쓴다 |
| 연습 | `e09090b056ef1f90f845419690065271` (`display: "대회연습"`) | **혼동 주의** |

두 월드는 트랙 길이·도로폭·콘 크기가 전부 다르다. 정답 기하는
[`config/world/<world_id>/`](config/world/README.md) 에 있다.

대회 월드 실측: 센터라인 **30.505 m**, 도로폭 **0.700~0.875 m(평균 0.724)**,
콘 **0.18 × 0.18 × 0.38 m** 6개, 신호등 1개, 벽 4개.

### 카메라

- `/camera/image_raw` 는 **480×360**, **15 fps 고정**(`FrameDurationLimits: [66666, 66666]`).
  따라서 프레임 예산은 **66.7 ms**. 그보다 빠른 추론은 이득이 없다.
- publish 이미지의 **유효 내참**: `f = 261.559`, `cx = 231.820`, `cy = 169.603`,
  FOV **92.29° × 72.42°**. 640×480 기준 원시 캘리브레이션(`fx 387.89` 등)을 그대로 쓰면 안 된다.
- **`/camera/camera_info` 는 신뢰할 수 없다.** `camera_info_url` 이 비어 있어 undistort 후
  행렬을 담지 않는다.
- IR-cut 없는 OV5647 이고 **AWB 가 켜져 있다**. 색 왜곡이 고정 오프셋이 아니라 시간가변이라
  HSV 임계값은 실차에서 재보정해야 한다.

### 카메라 각도 (부호 함정)

- `/camera/tilt` 는 **명령 전용** 토픽이다. echo 해도 현재 각도를 알 수 없다.
  **실제 각도는 `/joint_states`** 의 `camera_tilt_joint` / `camera_pan_joint`.
- 토픽 규약은 **음수 = 아래**. 15° 아래 = `-0.262`, 20° 아래 = `-0.349`.
- 시뮬 실측(2026-08-20): `joint = +1 × command`. `config/sim/system.yaml` 에 고정했다.
  **실차는 SDF 축(`0 -1 0`)과 URDF 축(`0 1 0`)이 반대라 뒤집힐 수 있다** —
  `config/vehicle/system.yaml` 은 자동 판별(`0.0`)로 두었고 08-25 에 재측정한다.
- 투영 코드에서 URDF 규약(+ 가 아래)으로 쓰려면 `t_urdf = -joint_value`.

### 차량과 규정

- 차량 폭 약 **0.195 m**, wheelbase 0.18 m, 최소회전반경 **0.4945 m**.
- **트랙 이탈은 네 바퀴가 모두 밖일 때**만. 중심선 기준 **|lateral| > 0.4125 m**.
- 콘 6개 모두 **좁은 쪽 통과 불가**(여유 0.077~0.085 m). 넓은 쪽 0.44 m 로만 지날 수 있다.
- 센터라인의 **11.9% 가 최소회전반경보다 급하다** — 순수 센터라인 추종은 물리적으로 불가능.
- 패널티: 충돌 5초(누적), 이탈 5초, **빨간불 출발 10초**. 3분 초과 실격, **도전 1회**.
  주행 중 재부팅이 필요하면 기록 무효, 재측정 없음.

### 배포 제약

- 차량 pip 은 `ultralytics~=8.4`, `torch~=2.11`(CPU), `onnx`, `onnxruntime`, `ncnn~=1.0` 고정.
- **`pnnx` 는 차량에 없고 대회장에는 인터넷이 없다.** NCNN export 는 반드시 사전에
  노트북에서 끝내고 산출 디렉터리를 파일로 반입한다. 배경은
  [`docs/perception-primer.md`](docs/perception-primer.md).
- 기본 `PhysiCar-ROS` 와 하드웨어를 **임의 변경하면 실격**이다. topic/API 로만 붙는다.

## 빌드와 테스트

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install && source install/setup.bash
```

`--symlink-install` 이라 **기존 `.py` 내용 수정은 rebuild 불필요**하다. rebuild 가 필요한 건
`setup.py` 의 `console_scripts` 추가, `package.xml` 변경, 새 패키지, launch, C++ 뿐이다.

ROS 없이 도는 순수 로직 테스트:

```bash
PYTHONPATH=src/amet_perception python3 -m unittest discover -s src/amet_perception/test -p 'test_*.py'
python3 -m unittest discover -s tools/perception/data_collection -p 'test_*.py'
```

새 로직은 이 관례를 따른다 — **순수 함수를 별도 모듈로 분리하고 ROS 없이 테스트**한다
(`camera_geometry.py`, `sim_truth.py`, `session_meta.py`, `check_bag.py` 가 그 예).

## 작업 규칙

- **공유 지점을 말없이 고치지 않는다.** `amet_msgs`, `perception_node.py`, 공통 launch,
  `package.xml`, 공통 profile 은 팀 채널에 알리고 한 사람이 통합한다
  ([`docs/perception-workflow.md`](docs/perception-workflow.md)).
- 역할: 장원정 — 데이터 수집, 장원태 — OpenCV 차로 인지, 안승현 — 학습 기반 인지·데이터 가공.
- `src/amet_perception/amet_perception/opencv/` 는 차로 인지 담당 영역이다.
- 커밋 전 위 테스트를 돌린다. `main` 에 직접 커밋하는 팀 관례를 따른다.
- 데이터셋·모델 산출물은 Git 에 넣지 않는다(`.gitignore` 참고). `datasets/manifest.yaml`,
  `models/manifest.yaml` 에 메타데이터만 남긴다.

## 문서

| 문서 | 언제 |
|---|---|
| [`docs/perception-s2-runbook.md`](docs/perception-s2-runbook.md) | **시뮬에서 수집을 처음 돌릴 때** |
| [`docs/perception-primer.md`](docs/perception-primer.md) | 학습 모델·export 가 처음일 때 |
| [`docs/perception-workflow.md`](docs/perception-workflow.md) | 역할·토픽·디렉터리 규칙 |
| [`docs/interfaces.md`](docs/interfaces.md) | 메시지 계약 |
| [`config/world/README.md`](config/world/README.md) | 월드 정답 기하 |
