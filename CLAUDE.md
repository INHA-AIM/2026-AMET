# CLAUDE.md

> 대회 당시 기록입니다. 현재 실행 명령과 실차 설정은 [main 안내](README.md)를 따르세요.
> 시뮬 서비스는 종료됐고 구형 실행 명령과 주행 허용 조건은 현재와 다릅니다.

2026 AMET 자율주행 해커톤 (INHA-AIM 팀 A.I.M, 팀 번호 9) 코드베이스.
대회는 **2026-08-25~27**, 주행 평가는 08-27.

## 지금 할 일

**검출기 배포와 binary road Sem 실험 경로까지 붙였다(2026-08-24).** 남은 것은
**Pi 실측**과 **road Sem 라벨 생성·학습·채택 평가**다.

| 무엇 | 어디 | 상태 |
|---|---|---|
| 녹화 원본 (bag) | `data/sessions/` — **12 세션 1.9 GB**. 08-23 의 4 세션은 검출기 출력까지 담은 18 토픽 | 완료 |
| **학습 세트 (현재)** | **`data/training/cones_v15/`** — 왜곡·시각정합·패널기하·색정제 전부 반영 | **현재** |
| 학습 세트 (대조군) | `cones_v3` (보정 전), `cones_v9`·`cones_v10` (중간) | 비교용 |
| 학습 세트 (폐기) | `cones_v1` — 신호등 라벨이 박스 하나만큼 아래로 | **쓰지 말 것** |
| **배포 모델** | `models/object_detection/v15_refined/best_ncnn_model/` | **현재** |
| 검출기 노드 | `amet_perception/detector_node.py` + `amet_bringup/launch/detector.launch.py` | 완료 |
| **v15 시뮬 통합 검증** | [`docs/perception-v15-sim-validation.md`](docs/perception-v15-sim-validation.md) | 도구·회귀 테스트 완료, **v15 bag 녹화 대기** |
| road source layer/학습 도구 | `generate_road_labels.py` + `build_road_sem_dataset.py` | 구현·샘플 검증 완료 |
| road runtime | `road_sem_node.py` + 독립 `road_sem.launch.py` | shadow 준비, **모델 미학습** |

계보와 각 단계의 근거는 [학습 runbook 맨 앞 "현재 상태"](docs/perception-training-runbook.md).
중간 산출물 `cones_v4`~`v8` 은 삭제했다 — 문서 번호 절에 나오면 그 시점 기록이다.

학습 결과 (RTX 4060 Ti, `yolo26n` imgsz 320, 100 epochs, `hsv_v=0.8`).
데이터는 8 세션 전부로 고정하고 **라벨링 기법만** 바꿔 비교했다:

| 학습 세트 | 무엇이 다른가 | mAP50 | mAP50-95 |
|---|---|---:|---:|
| `cones_v3` | 왜곡·시각정합 **전** | 0.6362 | 0.4376 |
| `cones_v9` | + 왜곡 + 지연 + header 정합 | 0.9000 | 0.6740 |
| **`cones_v10`** | **+ 신호등 2 m 한계** | **0.9744** | **0.8156** |
| `cones_v12` | + 패널 기하 + 색 정제 | 학습 중 | — |

**라벨 보정이 mAP50 을 0.264 올렸다.** v3 는 자기 라벨로 학습하고 자기 라벨로 평가했는데도
낮다 — 라벨이 내부적으로 일관되지 않으면 배울 수 없다는 뜻이다.

조도 증강(`hsv_v=0.8`)은 표준 조도에서 1.5%p 를 내주고 어두운 쪽에서 7.0%p 를 얻는다
(평탄도 0.85 → 0.99). 도전 1회에 대회장 조도를 모르므로 **채택했다.**
그 스윕은 폐기된 `cones_v1` 기준이지만 증강 효과 자체는 라벨과 무관하다.
절차와 근거는 [학습 runbook](docs/perception-training-runbook.md) §3·§22.

> **신호등 라벨 오류는 수정됐다 (2026-08-22, 커밋 `d26f61f`).** 원인은 SDF 로 확정 — `light1`
> 은 모델 원점이 바닥이고 collision 박스 중심이 **+0.0707 m** 위인데(콘은 오프셋 0) 중심으로
> 가정했다. `config/world/<id>/collision_offsets.json` 으로 보정해 전 세션 재생성 완료
> (`cones_v1` → `cones_v3`). **다만 그 전에 낸 `traffic_light` AP 0.60 은 여전히 무효다** —
> train·val 이 같이 틀렸던 숫자다. 콘 결과와 조도 스윕 결론은 유효하다. **재학습이 필요하다.**

**다음 (우선순위 순)**

1. **v15 시뮬 통합 검증** — 자율주행 1랩(`20260824_083924_v15_auto_lap`)은 **합격**했다
   (지연 35.6 ms, 근거리 콘 recall 1.000, 유령 검출 0.059 = v12 와 동일, 거짓 GO 0).
   남은 것은 **출발선 세션을 빨강에서 시작해** 다시 녹화하는 것이다 — 초록 고정 세션은
   `green_flag` 이월을 판정할 수 없다
2. **Pi 실측** — 프레임 예산 66.7 ms 안에 드는지. **`ncnn_threads` 를 1/2/4 로 바꿔가며,
   다른 노드를 모두 띄운 상태에서** 잰다(한가한 Pi 값은 의미가 적다). NCNN 스레드 수가
   가용 코어보다 많으면 스핀 대기로 **15배** 느려진다 — 코드스페이스에서 320 ms 였던 것이
   스레드 1 에서 21 ms 였다(s2-runbook §6.6). `OMP_WAIT_POLICY=passive` 가 안전망이다
3. **신호등 인식 상한 실측** — 학습은 2 m 까지지만 실제 검출 상한은 재봐야 안다.
   보고 임계를 4 px 로 열어 뒀고 rqt 디버그 이미지에 크기·거리가 찍힌다(s2-runbook §7)
4. **binary road Sem 학습·평가** — 초기 구성은 `Sem road + 기존 HSV centerline + CV road
   fallback`으로 결정했다. 공통 launch는 아직 바꾸지 않았다. 자동라벨부터 shadow 활성화까지
   [road Sem runbook](docs/perception-road-sem-runbook.md)을 따른다
5. **원태 신호등 노드와 통합** — `opencv/traffic_light.py`. 고정 ROI(`x≥300`)를 bbox 로
   바꾸고 그쪽을 fallback 으로. 판제 인터페이스 합의가 먼저다
6. **콘 라벨을 원뿔 실루엣으로** — collision 직육면체로 만들어서 0.8 m 에서 폭 1.21~1.25배
   과대다(s2-runbook §9.1). 신호등을 패널 기하로 바꿨던 것과 같은 작업이고, 표본은
   `20260823_213506_cones_scattered` 에 있다(6개 콘 전부 0.21~0.40 m 접근)
7. **남은 데이터 보강** — ~~콘 재배치~~(08-23 완료: 슬라럼 + 분산 2 세션), 속도 변화
8. ~~S4 오버레이~~ / ~~신호등 라벨 수정~~ / ~~검출기 시뮬 검증~~ / ~~min_box_px 클래스별~~ /
   ~~패널 기하~~ / ~~색 정제~~ / ~~HSV 후처리~~ / ~~지연 원인 규명~~ — 완료

수집 노드는 **반드시 `--params-file config/system.yaml` 과 함께** 띄운다. 빠뜨리면
`use_sim_time` 이 false 로 돌아 정답 pose 만 시스템 시계로 찍히고, **프레임 수·검출률·지연은
정상으로 보이는데** 자동 라벨과 `validate_sim.py` pose 매칭이 전부 실패한다(s2-runbook §10.1).
`record_session.sh` 가 녹화 전에 잡아 준다.

수집을 다시 할 때는 노드 둘을 띄우고:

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

물체 pose 해석 (2026-08-22 SDF 확인) — **시뮬 API 의 pose 는 모델 원점**이고 박스 중심이
아니다. 콘은 원점이 곧 중심(model z = 0.19 = size.z/2, collision 오프셋 0)이지만 **신호등은
원점이 바닥이고 패널 중심이 +0.0707 m 위**다(`/sim/api/traffic_lights` 의 `panel.pz`=0.07206
과 일치). 보정 없이 투영하면 신호등 라벨이 박스 하나만큼 아래로 밀린다 — 실제로 발생했다.
오프셋 표는 [`config/world/<world_id>/collision_offsets.json`](config/world/README.md)
(`tools/perception/dataset/extract_world_offsets.py` 가 월드 SDF 에서 생성).

**콘도 collision 이 박스라서 라벨이 실루엣보다 크다** (2026-08-23 확인). collision 은
`0.18 × 0.18 × 0.38` 직육면체인데 보이는 메쉬는 원뿔이다 — 0.8 m 에서 폭 **1.21~1.25배**,
1.5 m 에서 1.10배, 3 m 에서 1.04배, 5 m 에서 1.02배. 근거리·측면에서 눈에 띈다.
**카메라 장착 위치 때문이 아니다** — `camera_projection.py` 는 틸트 피벗·암과
`base_to_optical()` 로 이미 반영한다. 원인·수정 방향은 s2-runbook §9.1.

라벨 박스는 **collision 기준**(0.0326 × 0.08 × 0.1415)이고, 눈에 보이는 패널은 더 얇다
(body 0.008 × 0.08 × 0.1422, pitch -10°, 램프 반지름 0.0278 이 x 로 ~0.0126 까지 돌출).
근거리·사각에서 박스가 실제 패널보다 두꺼워질 수 있다 — 더 조이려면 `panel` 기하를 쓴다
(`/sim_truth_publisher/traffic_lights` 에 `px 0.00751, pz 0.07206, pitch -0.1745,
lamp_r 0.02784` 로 들어온다). 시뮬 카메라에는 렌즈 왜곡도 설정돼 있다
(`k1=-0.045, k2=-0.0001, k3=0.001, p1=-0.0003, p2=-0.0001`, center 0.5 0.5) — 우리 투영은
핀홀이라 화면 중앙 근처는 0.3 px 수준이지만 가장자리에서는 커진다. 둘 다 **S4 오버레이로
화면 중앙/가장자리를 나눠 재측정한 뒤** 필요하면 모델링한다.

**신호등 색 변경이 카메라에 반영되지 않을 수 있다** (2026-08-24 확인). 시뮬은 색 변경을
'램프색이 구워진 모델 remove+create' 로 하는데 gz **센서** 렌더 씬이 그 교체를 놓친다 —
웹 뷰어는 바뀌는데 `/camera/image_raw` 는 그대로다(실측: 점등 GREEN 550 px 고정, API 는
red/green/red). API 는 상태를 **먼저 커밋하고 롤백하지 않으므로**(`sim_api.py`
`_set_light_target` / `_finish_yellow`) 이때 **틀리는 쪽은 정답이다.** `/sim/api/reset` 은
"Light STATES are preserved" 라 못 고친다. **뷰어를 근거로 삼지 말 것** — 녹화 전에
`record_session.sh` 가 카메라와 대조한다. 색 전환 장면은 08-23 세션 재생으로 검증한다
(s2-runbook §10).

**신호등 색(적/녹)은 `/sim/api/objects` 에 없다.** `/sim/api/traffic_lights` 의 `state` 에만
있고, 그래서 `sim_truth_publisher` 가 `~/traffic_lights` 로 재발행하며 녹화 필수 토픽이다.
빨간불 출발이 10초 패널티이므로 색 없는 수집은 쓸 수 없다.

주행 방향은 **반시계(CCW)** 다 — `route.json` waypoint 순서(shoelace 면적 +35.56 m²)와
2026-08-21 수집 5세션 궤적(+34~36 m², yaw 누적 +330~+352°)이 모두 CCW.
세션 `meta.json` 의 `scenario` 에 "시계방향"이라 적힌 것은 **오기**다.

### 카메라

- `/camera/image_raw` 는 **480×360**, **15 fps 고정**(`FrameDurationLimits: [66666, 66666]`).
  따라서 프레임 예산은 **66.7 ms**. 그보다 빠른 추론은 이득이 없다.
- publish 이미지의 **유효 내참**: `f = 261.559`, `cx = 231.820`, `cy = 169.603`,
  FOV **92.29° × 72.42°**. 640×480 기준 원시 캘리브레이션(`fx 387.89` 등)을 그대로 쓰면 안 된다.
- **`/camera/camera_info` 는 신뢰할 수 없다.** `camera_info_url` 이 비어 있어 undistort 후
  행렬을 담지 않는다.
- IR-cut 없는 OV5647 이고 **AWB 가 켜져 있다**. 색 왜곡이 고정 오프셋이 아니라 시간가변이라
  HSV 임계값은 실차에서 재보정해야 한다.
- **시뮬에서 조도를 바꿀 방법은 없다.** `/sim/api/brightness` (웹 UI 슬라이더)는 gz 센서
  렌더에 닿지 않는다 — 웹 뷰어의 조명과 **웹서버가 내보내는 이미지에만** 곱해진다
  (`state_manager.get_camera_image` 의 `ImageEnhance.Brightness`). ROS 토픽
  `/camera/image_raw/compressed` 는 전혀 변하지 않는다(2026-08-21 실측: 0.2~2.0 전부
  평균밝기 147.48, 편차 0.00). 주최측 주석도 "gz sensor render scene ignores runtime light
  changes — 태양을 지워도 카메라 이미지는 그대로"라고 적어 뒀다.
  **조도 다양성은 학습 시 증강으로만 얻는다** — 플랫폼이 하는 것도 픽셀 곱이라 수학적으로 동일하다.

### 카메라 각도 (부호 함정)

- `/camera/tilt` 는 **명령 전용** 토픽이다. echo 해도 현재 각도를 알 수 없다.
  **실제 각도는 `/joint_states`** 의 `camera_tilt_joint` / `camera_pan_joint`.
- 토픽 규약은 **음수 = 아래**. 15° 아래 = `-0.262`, 20° 아래 = `-0.349`.
- 시뮬 실측(2026-08-20): `joint = +1 × command`이며 통합 `config/system.yaml`은 자동 판별(`0.0`)을 사용한다.
  **실차는 SDF 축(`0 -1 0`)과 URDF 축(`0 1 0`)이 반대라 뒤집힐 수 있다** —
  실차에서도 자동 판별 결과를 확인하고 필요하면 실측 부호로 고정한다.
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
- **NCNN 디렉터리 이름은 `*_ncnn_model` 로 끝나야 한다.** ultralytics 가 내용이 아니라
  이름 접미사로 포맷을 판별한다(`autobackend.py:113`). 이름을 바꾸면 로드가 실패하는데,
  대회장에서는 `pnnx` 가 없어 재export 가 불가능하다. 로드 시 `task="detect"` 도 명시한다.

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
python3 -m unittest discover -s tools/perception/vehicle_logging -p 'test_*.py'
PYTHONPATH=tools/perception/dataset python3 -m unittest discover -s tools/perception/dataset -p 'test_*.py'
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
- **라벨을 만들면 학습 전에 S4 오버레이를 먼저 본다** (`overlay_labels.py`). mAP 는 train 과
  val 이 **같이 틀리면 정상으로 보인다** — 2026-08-21 에 신호등 라벨이 박스 하나만큼 밀린 채
  학습이 끝난 뒤에야 발견했다(그 학습의 traffic_light 지표는 무효).
- **데이터 실체는 `data/` 한 곳에만 둔다** — `sessions/`(녹화+라벨), `captures/`(영상),
  `training/`(학습 세트), `exports/`(내보낼 압축). 데이터 실체와 전체 `runs/`는 Git에 넣지
  않는다. 팀 개발에 선택한 소형 모델만 `models/object_detection/`에 커밋하고
  `models/manifest.yaml`에 기록한다. 규칙은 [`data/README.md`](data/README.md)와
  [`models/README.md`](models/README.md)를 따른다.
- 라벨/수집 도구는 실행할 때마다 `data/manifest.yaml` 을 고친다. **추적 파일이라 바로
  커밋**해야 다음 사람의 `git pull --rebase` 가 막히지 않는다.

## 문서

| 문서 | 언제 |
|---|---|
| [`docs/vehicle-run-commands.md`](docs/vehicle-run-commands.md) | **실차 연습 세션 — 브랜치 전환·녹화·시험 순서** |
| [`docs/perception-s2-runbook.md`](docs/perception-s2-runbook.md) | **시뮬에서 수집을 처음 돌릴 때** |
| [`docs/perception-primer.md`](docs/perception-primer.md) | 학습 모델·export 가 처음일 때 |
| [`docs/perception-training-runbook.md`](docs/perception-training-runbook.md) | **로컬에서 학습을 돌릴 때 (조도 증강·분할·평가)** |
| [`docs/perception-workflow.md`](docs/perception-workflow.md) | 역할·토픽·디렉터리 규칙 |
| [`docs/interfaces.md`](docs/interfaces.md) | 메시지 계약 |
| [`config/world/README.md`](config/world/README.md) | 월드 정답 기하 |
| [`data/README.md`](data/README.md) | **데이터를 어디에 저장하고 어떻게 꺼내나** |
