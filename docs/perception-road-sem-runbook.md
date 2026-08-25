# Binary Road Sem 자동라벨·학습·런타임 runbook

## 현재 상태 (2026-08-25)

`road_binary_v2`와 `road_binary_v3` 학습·NCNN export를 마쳤고, 동일 holdout과 13개 bag
세션 비교에서 **v3를 시뮬 shadow 후보로 선택했다**. 다만 connected/empty 정적 gate가 아직
남아 있어 정식 배포 모델로 등록하지 않았다. 따라서 공통 `amet.launch.py`와 기존
`/amet/perception/planning_lane` 발행자는 바뀌지 않았다. 상세 결과와 독립 실행 명령은
[`perception-road-v3-sim-validation.md`](perception-road-v3-sim-validation.md)를 따른다.

재생성 가능한 실행 산출물은 팀 레포 밖의 워크스페이스 `runs/`에 둔다.

```text
../runs/semantic/
├── road_binary_v2/        # 비교 기준
├── road_binary_v3/        # 시뮬 shadow 후보, PT/NCNN와 평가·bag 결과
└── road_binary_v2_smoke/  # 1 epoch 학습 파이프라인 확인용
```

초기 구조는 다음으로 고정한다.

```text
같은 480x360 카메라 프레임
├── 기존 HSV YellowCenterlineDetector -> path/centerline
└── y=72:360 crop -> YOLO26n-sem -> road mask -> metric BEV -> drivable grid
                                              └── invalid면 같은 프레임 CV road fallback
                         ↓
              기존 PlanningLaneResult
```

- 기존 [`opencv/bev.py`](../src/amet_perception/amet_perception/opencv/bev.py)는 수정하지 않는다.
- `amet_msgs`, 판단·제어 인터페이스도 수정하지 않는다.
- 흰 경계선은 `road_full`에 **전체 두께를 포함**한다. 선 밖 바닥을 부풀려 넣지는 않는다.
- 검증 중 출력은 `/amet/perception/planning_lane_sem`, 기존 출력은
  `/amet/perception/planning_lane`이다.

## 1. 정본 source layer

세션의 기존 `dataset/images/` 옆에 다음을 만든다.

```text
dataset/road_layers/
├── road_full/
├── center_marking_yellow/
├── outer_boundary_white/
├── ignore/
├── schema.yaml
├── frame_meta.jsonl
└── overlays/
```

각 layer는 같은 stem의 8-bit binary PNG다. `road_full`은 두 marking과 겹친다. 정본을
겹치는 layer로 보존해야 나중에 binary와 배타적 multiclass를 모두 재생성할 수 있다.

```text
binary:    0=background, 1=road_full, 255=ignore
multiclass road_base = road_full - center_marking_yellow - outer_boundary_white
```

## 1.5 투영 각 — 값 하나, 소비자 셋

라벨·평가·런타임 BEV는 **같은 각을 써야 한다.** 어긋나면 모델이 배운 마스크와
판제가 받는 미터가 서로 다른 좌표를 가리킨다.

| 소비자 | 상수 |
|---|---|
| 런타임 BEV (판제 입력) | `opencv/bev.py` `CAMERA_PITCH_DOWN_DEG = 17` |
| road 자동 라벨 | `road_label_geometry.ROAD_EFFECTIVE_PITCH_DOWN_DEG = 17.0` |
| 채택 평가 | `evaluate_road_sem.py` — 위 상수를 import |

**17°는 물리 각이 아니다.** joint 실측은 15.181°이고, 17°는 남은 카메라 모델
오차를 흡수한 경험값이다. 같은 잔차를 주점 보정으로 흡수할 수도 있다
(`camera_projection.ROW_OFFSET_MEASURED_PX = -6.5`, 측정 기록으로만 남아 있고
적용하지 않는다). **둘을 겹쳐 쓰면 두 번 보정된다.**

### 왜 유효각을 골랐나

정합 품질로는 못 고른다. 콘 접지선 220개로 거리대별 비교해도 우열이 안 나고
(콘은 크기와 거리가 같은 변수라 마스크 편향과 기하 오차가 분리되지 않는다),
절대 폭으로도 안 된다 — 실선이 `route.outer`에서 몇 cm 안쪽에 그려지는지를
모르기 때문이다. 라벨 구간(0.3~4 m)에서 두 방식 차이는 **0.8 px 미만**이다.

갈린 것은 시스템 정합이다. 판제가 읽는 BEV가 17°이고 현재 학습셋
`road_binary_v3`도 17°로 만들어졌다. `opencv/bev.py`는 차로 인지 담당 영역이라
임의로 못 바꾸므로 라벨 쪽을 맞춘다.

### 알려진 한계

17°에는 **오늘의 틸트 15° 명령이 녹아 있다.** 틸트를 바꾸면 같이 틀어진다 —
18°에서 10 px, 20°에서 18 px. 주점 보정 방식은 실측각을 그대로 쓰므로 각도가
바뀌어도 유지된다. 실차 캘리브레이션을 다시 할 때는 그쪽이 옳고, **세 상수를
함께** 옮겨야 한다.

`test_generate_road_labels.py`가 `opencv/bev.py`를 직접 읽어 라벨 각과 대조하고,
두 보정이 동시에 살아 있는 상태도 잡는다.

> **정정 (2026-08-25).** 커밋 `9fd3a7d` 메시지는 "행 오프셋 쪽을 남겼다 — main이
> 택한 규약"이라고 적었는데 **틀렸다.** `road_label_geometry`만 그랬고, 실제로
> 돌아가던 학습셋과 판제 BEV는 17°였다. 최신 데이터셋의 `schema.yaml`을 보지 않고
> 판단한 것이 원인이다. `633fe80`이 17°로 통일해 바로잡았고, 그 사이 주점 보정으로
> 재생성됐던 `brightness_2.0` 세션도 되돌렸다.

## 2. 시뮬 자동라벨

학습 PC에는 ROS 설치 없이 `rosbags`만 있으면 된다.

```bash
pip install rosbags
python3 tools/perception/dataset/generate_road_labels.py \
  data/sessions/20260821_123251_brightness_0.2 --strict
```

스크립트는 route의 inner/outer polygon을 프레임 pose와 tilt로 투영한다. `road_full` 양성은
현재 route 기준 후방 0.75 m부터 전방 누적 경로거리 4.0 m까지다. 실제 주행 BEV의 2.0 m보다
여유를 둔 2.25 m 이후와 이 범위 밖에서 보이는 반대편·이후 route는, 같은 아스팔트를
background로 오학습하거나 원거리 투영 오차를 학습하지 않도록 `ignore`로 둔다. 카메라
joint 실측값은 메타데이터에 별도로 보존하지만, 투영 각도의 정본은
`config/system.yaml`의 시뮬 설정값 15°다. 노란
점선과 흰 외곽선은 local route 주변 metric band 안에서만 HSV로 추출하며 콘·신호등 투영
bbox도 `ignore`다. 실행 직후 `data/manifest.yaml`이 바뀌므로 목록을 커밋한다.

한 번에 전 세션을 만들 때:

```bash
for session in data/sessions/*; do
  python3 tools/perception/dataset/generate_road_labels.py "$session" --strict
done
```

학습 전 `road_layers/overlays/`의 50장을 사람이 확인한다. 직선·코너·좌우 offset·출발선을
모두 보고 다음을 확인한다.

- `road_full`이 흰 선의 바깥 edge까지만 포함하는가
- 노란/흰 marking이 펜스·잔디·콘으로 번지지 않는가
- 화면을 가로지르는 polygon 연결, 뒤집힘, 빈 mask가 없는가
- `audit.json`의 `empty_road_frames`, `crop_violating_frames`,
  `layer_invariant_failures`가 0인가
- y=180/240/300에서 양쪽 흰 선이 보이는 표본의
  `visible_boundary_error_p95_px`가 5 px 이하인가

marking만 틀렸고 road가 맞으면 binary 학습은 진행할 수 있다. marking PNG는 수정/review
대상으로 남긴다.

## 3. binary 학습셋

```bash
python3 tools/perception/dataset/build_road_sem_dataset.py \
  --name road_binary_v2 --schema binary
git add data/manifest.yaml
git commit -m "data: road binary 학습셋 등록"
```

고정 규칙:

- `20260822_194257_offset_right` 전체가 val이며 train과 source session이 겹치지 않는다.
- train은 progress 0.1 m, lateral 0.05 m, heading 5도 bin별 한 프레임만 남긴다.
- `start_line_light`는 최대 50장이다.
- 모든 0.3~1.0 m road 픽셀이 crop 아래면 y=72를 자르고 320×192 rect 입력을 쓴다.
- crop 위반이 한 장이라도 있으면 자동으로 full-frame 320×256로 바뀐다.

생성물은 `data/training/road_binary_v2/`에 있고 Git에 넣지 않는다. `build_manifest.yaml`의
`crop_top_px`와 `network_input_hw`는 학습·export·runtime 설정의 정본이다.
`masks/`는 loss용 0/1/255이고, `evaluation_masks/`는 콘 bbox 아래 원래 road를 보존한
주행 metric 전용 0/1 정답이다.

v3 다양성 대조군은 같은 holdout을 유지하면서 pose bin마다 시간·세션 순서상 고르게 최대
3장을 남긴다. v2의 최대 1장보다 조도·시간 변화가 더 많이 보존된다. 현재 생성 결과는
train 4,150장, val 1,739장이며 아직 학습하지 않았다.

```bash
python3 tools/perception/dataset/build_road_sem_dataset.py \
  --name road_binary_v3 --schema binary --max-per-bin 3
```

학습셋에서 train/val 표본을 한 폴더에서 직접 검수하려면 다음을 실행한다. 녹색은 road,
흰 선은 mask 경계, 자홍색은 ignore다.

```bash
python3 tools/perception/dataset/visualize_road_sem_dataset.py \
  --data data/training/road_binary_v2/amet_road_binary.yaml
```

특정 hard frame을 표본 50장에 더해 항상 렌더링하려면 `--include-stems stem1 stem2 ...`를
붙인다. 녹색은 현재 local road 양성이고, 멀리 보이는 반대편 route의 자홍색은 loss에서
제외되는 `ignore`다.

## 4. 학습과 NCNN export

인터넷 가능한 GPU PC에 팀이 사용하는 YOLO26 semantic 지원 Ultralytics와
워크스페이스 `../models/pretrained/yolo26n-sem.pt`, NCNN export용 `pnnx`를 먼저 준비한다.
이 파일은 우리 road 결과가 아니라 학습 시작점인 semantic 사전학습 가중치다.

```bash
python3 tools/perception/dataset/train_road_sem.py \
  --data data/training/road_binary_v2/amet_road_binary.yaml \
  --model ../models/pretrained/yolo26n-sem.pt \
  --project ../runs/semantic --name road_binary_v2 \
  --epochs 100 --batch 32 --device 0 --export-ncnn
```

도구가 고정하는 주요 값은 `rect=True`, `imgsz=320`, seed 9, mosaic/mixup/copy-paste 0,
`hsv_h=0.03 hsv_s=0.5 hsv_v=0.8 translate=0.05 scale=0.20 fliplr=0.5 degrees=0`이다.
export 크기는 build manifest의 192×320 또는 256×320을 그대로 쓴다.

## 5. 채택 평가

PyTorch를 평가하면서 기존 CV road와 같은 val 프레임에서 비교한다. 그 다음 NCNN을
`--model`로, PyTorch를 `--reference-model`로 넣어 class-map parity를 잰다.

```bash
python3 tools/perception/dataset/evaluate_road_sem.py \
  --model ../runs/semantic/road_binary_v2/weights/best.pt \
  --data data/training/road_binary_v2/amet_road_binary.yaml \
  --output ../runs/semantic/road_binary_v2/evaluation_pt.json

python3 tools/perception/dataset/evaluate_road_sem.py \
  --model ../runs/semantic/road_binary_v2/weights/best_ncnn_model \
  --reference-model ../runs/semantic/road_binary_v2/weights/best.pt \
  --data data/training/road_binary_v2/amet_road_binary.yaml \
  --output ../runs/semantic/road_binary_v2/evaluation_ncnn.json
```

`gates`가 전부 true여야 한다.

- 0.3/0.5/0.75/1.0 m 좌우 경계 절대오차 p95 ≤ 0.03 m
- 바깥쪽 0.05 m 초과 확장 비율 < 0.5%
- 유효 connected/plausible mask ≥ 99%, empty 0건
- 기존 CV보다 위험한 바깥 경계 오류가 적음
- PT/NCNN class-map IoU ≥ 0.99

등록 스크립트도 이 gate를 다시 검사한다. 통과 전에는 `models/`를 바꾸지 않는다.

```bash
python3 tools/perception/dataset/register_road_sem_model.py \
  --evaluation ../runs/semantic/road_binary_v2/evaluation_ncnn.json \
  --best ../runs/semantic/road_binary_v2/weights/best.pt \
  --ncnn ../runs/semantic/road_binary_v2/weights/best_ncnn_model \
  --version v2_binary
```

## 6. shadow runtime

먼저 perception package를 다시 빌드한다. standalone launch만 사용하므로 기존 전체 launch와
동시에 실행해도 출력 topic은 겹치지 않는다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to amet_perception amet_bringup
source install/setup.bash

ros2 launch amet_bringup road_sem_v3_validation.launch.py
```

shadow 검증과 모든 gate 통과 후 등록한 모델 경로는
`models/road_segmentation/v2_binary/best_ncnn_model`이다.

관찰할 topic:

```bash
ros2 topic hz /amet_road_sem_v3_validation/debug/compressed
ros2 topic echo /amet_road_sem_v3_validation/latency
ros2 topic echo /amet_road_sem_v3_validation/diagnostics
```

Sem이 비었거나 차량 하단과 연결되지 않거나 x=0.2~0.6 m의 road 폭 중앙값이
0.4~1.1 m 밖이면 `source=cv_fallback`이 된다. centerline의 valid/confidence/path는 기존
`YellowCenterlineDetector` 결과다.

활성화 전 detector/Sem의 `ncnn_threads`를 `(1,1)`, `(1,2)`, `(2,1)`, `(2,2)`로 바꾸어
전체 스택에서 측정한다. Sem ≥10 Hz(선호 15), p95 ≤100 ms, max gap <200 ms,
`MemAvailable` ≥1.5 GB, swap/page-in/OOM·thermal throttling 없음과 detector recall 유지가
모두 필요하다. 통과 후에만 별도 커밋으로 output topic을 기존 planning topic으로 바꾸고,
기존 CV 발행자와 상호 배타적인 profile launch를 만든다.

## 7. 실차 sim2real

먼저 480×360 원본 프레임을 준비하고 sim 모델로 **검수 후보**를 만든다.

```bash
python3 tools/perception/dataset/pseudo_label_real_road.py \
  data/captures/frames/<실차세션> \
  --model models/road_segmentation/v2_binary/best_ncnn_model \
  --output data/sessions/<실차세션>/dataset
```

`frame_meta.jsonl`의 accept/review/reject는 품질 선별이지 정답 인증이 아니다. overlay와 PNG를
사람이 확인·수정한 뒤에만 다음 필드를 바꾼다.

```json
{"human_reviewed":true,"review_action":"corrected"}
```

- train: `review_action=accepted` 또는 `corrected`
- 고정 50~100장 gold: `review_action=gold` — 절대 train에 들어가지 않음
- 수정하지 않은 자동 후보: `human_reviewed=false` 유지 — builder가 거부

Roboflow는 private workspace가 있을 때 mask 수정 UI로만 써도 된다. 정본 PNG,
`frame_meta.jsonl`, `schema.yaml`은 로컬에 유지한다.

```bash
python3 tools/perception/dataset/build_road_sim2real_dataset.py \
  --sim-data data/training/road_binary_v2/amet_road_binary.yaml \
  --real-layers data/sessions/<실차세션>/dataset/road_layers \
  --name road_binary_sim2real_v1 --real-fraction 0.40

python3 tools/perception/dataset/train_road_sem.py \
  --data data/training/road_binary_sim2real_v1/amet_road_binary_sim2real.yaml \
  --model models/road_segmentation/v2_binary/weights/best.pt \
  --project ../runs/semantic --name road_binary_sim2real_v1 \
  --epochs 30 --lr0 0.001 --device 0 --export-ncnn
```

주 YAML의 val은 real gold다. 별도 `amet_road_binary_sim_holdout.yaml`로 시뮬 holdout도 평가한다.
real 위험 경계오차가 개선되고 sim 위험오차가 이전보다 10% 넘게 나빠지지 않을 때만 새 후보를
등록한다.

## 8. 파일 소유와 활성화 경계

이번 기능은 새 파일과 독립 launch로 격리했다. 공유 지점은
[`setup.py`](../src/amet_perception/setup.py)의 console entry 하나뿐이다. 공통 launch/profile,
기존 CV 구현, 메시지, 판단·제어 코드는 모델 채택 전까지 건드리지 않는다. 활성화 커밋은 팀
채널에서 알리고 기존 publisher를 끄는 변경과 함께 해야 한다.
