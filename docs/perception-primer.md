# 인지 학습 파이프라인 입문

> 학습 모델을 처음 다루는 팀원을 위한 설명서. 왜 이런 단계를 거치는지에 초점을 둔다.
> 실제 절차와 역할 분담은 [perception-workflow.md](./perception-workflow.md) 를 본다.

## 0. 큰 그림

우리가 하려는 건 결국 이거다.

```text
시뮬레이터에서 사진을 모은다
        ↓
사진마다 "여기가 도로, 여기가 콘" 이라는 정답을 붙인다      ← 라벨
        ↓
그 정답을 보고 모델이 스스로 규칙을 익힌다                  ← 학습
        ↓
익힌 결과를 라즈베리파이가 빠르게 읽을 수 있는 형태로 바꾼다  ← 내보내기(export)
        ↓
차량에서 실행한다
```

마지막 두 단계가 생소할 텐데, 거기가 이 문서의 핵심이다. **학습이 잘 돼도 마지막
두 단계에서 막히면 아무것도 못 쓴다.** 그래서 오히려 학습보다 먼저 확인해야 한다.

---

## 1. 왜 bag 수집으로 바꾸는가

### 지금 방식의 한계

`tools/perception/data_collection/collect_frames.py` 는 카메라 토픽을 받아 JPEG 파일로
저장한다. 잘 동작하고, 사람이 눈으로 보는 데는 충분하다.

문제는 **사진만 남는다**는 점이다.

우리는 라벨을 손으로 찍지 않고 **자동으로 만들려고 한다.** 시뮬레이터가 트랙 경계와 콘
위치를 정확히 알고 있으니, 그걸 카메라 화면으로 투영하면 정답이 공짜로 나온다. 그런데
투영하려면 사진 한 장마다 이 세 가지를 **찍힌 그 순간의 값으로** 알아야 한다.

| 필요한 것 | 어디서 오나 |
|---|---|
| 차가 어디에 있었나 | `/odom` 또는 시뮬 API |
| 카메라가 몇 도로 숙여져 있었나 | `/joint_states` |
| 콘이 어디에 있었나 | 시뮬 API `/objects` |

사진만 있으면 이걸 알 수 없다. 풍경 사진 한 장으로는 지도 어디에서 찍었는지 알 수 없는
것과 같다. GPS·나침반 정보가 같이 붙어 있어야 지도에 올릴 수 있다.

### bag 이 해결하는 것

`ros2 bag` 은 ROS 의 기본 녹화 형식이다. **여러 토픽을 하나의 시계로 같이 기록한다.**

```bash
ros2 bag record /camera/image_raw/compressed /joint_states /odom /scan_filtered
```

이렇게 하면 사진과 각도와 위치가 같은 타임스탬프로 묶여서 저장된다. 나중에 "3.47초 시점의
사진과 그때의 카메라 각도"를 정확히 꺼낼 수 있다. **동기화가 공짜로 따라온다.**

덤으로 두 가지가 더 좋아진다.

- **재생할 수 있다.** `ros2 bag play` 로 그때 상황을 그대로 되돌린다. 투영 코드를 고치거나
  라벨 기준을 바꿔도 **다시 수집할 필요 없이** 라벨만 새로 만들면 된다. 이게 제일 크다.
- **표준 도구를 쓴다.** 파일 형식·재생·검사 도구가 이미 다 있다.

용량은 걱정 안 해도 된다. 480×360 JPEG 15 fps 면 시간당 약 1.4 GB 수준이다.

### 콘 위치는 토픽이 아니다

한 가지 걸리는 게 있다. 콘·신호등 위치는 `GET /sim/api/objects` 라는 **HTTP API** 로만
나온다. 토픽이 아니라서 bag 에 안 들어간다.

해결은 간단하다. 작은 노드가 그 API 를 주기적으로 읽어서 **ROS 토픽으로 다시 발행**하면
같은 bag, 같은 시계에 들어온다. `sim_truth_publisher` 가 그 일을 한다.

콘은 `movable: true` 라 차가 치면 실제로 밀린다. 그래서 시작할 때 한 번 받아두고 재사용하면
**충돌 이후 프레임의 라벨이 전부 틀어진다.** 프레임과 같은 시각의 값이 필요한 이유다.

### 참고할 만한 선례

[2026-HMAAC](https://github.com/ahnsh03/2026-HMAAC) 에 잘 만든 bag 파이프라인이 있다.
우리 `record_session.sh` 가 가져온 패턴 셋:

- [`scripts/record_eval_bag.sh`](https://github.com/ahnsh03/2026-HMAAC/blob/main/scripts/record_eval_bag.sh) — 토픽 목록을 `topics.txt` 로
  같이 남기고, **핵심 토픽이 없으면 녹화를 거부**한다. 우리는 여기에 하나 더 얹었다:
  카메라 각도가 안 맞으면(`camera_pose_hold/locked` 가 false) 수집 거부.
- [`scripts/run_session.sh`](https://github.com/ahnsh03/2026-HMAAC/blob/main/scripts/run_session.sh) — 세션마다 `meta.json` 에 git SHA·설정·
  호스트명을 자동 기록한다. 우리 `data/manifest.yaml` 은 `scenario`/`environment` 가 6건
  전부 `TODO` 인데, 이렇게 하면 사람이 안 적어도 남는다.
- [`scripts/topic_rates.sh`](https://github.com/ahnsh03/2026-HMAAC/blob/main/scripts/topic_rates.sh) — 녹화 전에 각 토픽 Hz 를 찍어본다.

---

## 2. 사전학습 가중치란 무엇이고 어디서 받나

### 왜 처음부터 학습하지 않나

모델을 완전히 백지에서 학습시키려면 수십만 장이 필요하다. 우리는 그럴 시간이 없다.

대신 **이미 COCO 같은 대규모 데이터로 학습된 모델**을 가져와서, 우리 데이터로 조금만 더
학습시킨다(fine-tuning). 이미 "물체의 윤곽", "가장자리", "질감" 같은 일반적인 시각 특징을
익힌 상태라서, 우리는 "이 모양이 콘이다" 만 가르치면 된다. 그래서 수천 장으로 충분하다.

그 출발점이 **사전학습 가중치**이고, `.pt` 파일 하나다.

### 받는 법

Ultralytics 가 자동으로 받는다. 이름만 적으면 없을 때 알아서 다운로드한다.

```python
from ultralytics import YOLO
model = YOLO("../models/pretrained/yolo26n.pt")   # 워크스페이스의 사전학습 cache
```

명령줄로도 된다.

```bash
yolo predict model=../models/pretrained/yolo26n.pt source=아무_이미지.jpg
```

출처는 `https://github.com/ultralytics/assets/releases/download/...` 이다.

우리가 쓸 후보 셋:

| 파일 | 무엇을 하나 | 우리 용도 |
|---|---|---|
| `yolo26n.pt` | 물체 검출 (네모 상자) | **콘·신호등 하우징** |
| `yolo26n-seg.pt` | 물체별 픽셀 마스크 + 상자 | 도로 + 콘 + 신호등을 한 모델로 |
| `yolo26n-sem.pt` | 화면 전체를 클래스별로 칠하기 | 도로만 따로 |

`n` 은 nano, 제일 작은 크기다. 라즈베리파이 CPU 로 돌려야 하므로 더 큰 것은 후보가 아니다.

> **지금 미리 받아 두자.** 대회장에는 인터넷이 없다. 자동 다운로드가 안 되면 그 자리에서
> 아무것도 못 한다.

---

## 3. 내보내기(export)가 무엇을 하는가

### 왜 `.pt` 를 그대로 못 쓰나

학습이 끝나면 `best.pt` 가 나온다. 이건 **PyTorch 형식**이다. PyTorch 는 학습을 위한
라이브러리라서 우리가 실행할 때는 필요 없는 것들을 잔뜩 들고 있다 — 미분 계산, 학습용
연산자, 큰 의존성.

라즈베리파이 5 는 GPU 가 없는 ARM CPU 다. 여기서 PyTorch 로 돌리면 느리다. Ultralytics
공식 Pi 5 벤치마크 기준(YOLO26n, 640 입력, 추론만):

| 실행 방식 | 한 장당 |
|---|---:|
| PyTorch | 299 ms |
| ONNX | 126 ms |
| OpenVINO | 105 ms |
| MNN | 92 ms |
| **NCNN** | **67 ms** |

같은 모델인데 **4.5배 차이**가 난다. 우리 카메라가 15 fps 니까 한 장에 66.7 ms 안에
끝내야 하는데, PyTorch 로는 시작도 못 한다.

### export = 번역

내보내기는 **같은 모델을 다른 실행 엔진이 읽을 수 있는 형식으로 번역**하는 작업이다.
모델이 배우는 내용은 그대로고, 표현 방식만 바뀐다.

```bash
yolo export model=best.pt format=ncnn imgsz=320
```

결과로 `best_ncnn_model/` 디렉터리가 생기고 안에 이런 게 들어 있다.

| 파일 | 내용 |
|---|---|
| `model.ncnn.param` | 신경망 **구조** — 어떤 층이 어떤 순서로 연결되는지 (텍스트) |
| `model.ncnn.bin` | **가중치** — 학습으로 얻은 숫자들 (바이너리) |
| `metadata.yaml` | 입력 크기, 클래스 이름 같은 부가 정보 |

**이 디렉터리를 차량에 복사하면 끝이다.** 파이썬에서는 원래 쓰던 방식 그대로 불러온다.

```python
model = YOLO("best_ncnn_model")   # .pt 대신 디렉터리를 준다
```

### NCNN 이 뭔가

**Tencent 가 만든 추론 전용 엔진**이다. 핵심은 셋.

- **추론만 한다.** 학습 기능이 없다. 그래서 가볍다.
- **모바일·임베디드 ARM CPU 에 최적화**돼 있다. 우리 라즈베리파이가 정확히 그 대상이다.
- **의존성이 거의 없다.** PyTorch 처럼 무거운 걸 안 깔아도 된다.

차량 이미지에 `ncnn~=1.0` 이 이미 설치돼 있다
([physicar-ros 의 pip 제약](https://github.com/physicar-ai/physicar-ros/blob/main/deploy/real/etc/pip/constraints.txt)).
즉 **실행 환경은 이미 준비돼 있다.**

### PNNX 가 뭔가

**PyTorch 모델을 NCNN 형식으로 바꿔주는 변환기**다. 이름이 PyTorch Neural Network eXchange
에서 왔고, NCNN 프로젝트에서 같이 만든다.

우리가 직접 다룰 일은 없다. `yolo export format=ncnn` 을 실행하면 Ultralytics 가 내부에서
PNNX 를 불러 쓴다. 순서는 이렇다.

```text
best.pt  ──PNNX──▶  중간 표현  ──▶  model.ncnn.param + model.ncnn.bin
```

[`ultralytics/utils/export/ncnn.py`](https://github.com/ultralytics/ultralytics/blob/main/ultralytics/utils/export/ncnn.py)
를 보면 `pnnx.export(...)` 를 호출하고, 중간 파일들은 끝나고 지운다.

### 여기가 함정이다

Ultralytics 는 export 를 실행하는 **그 순간에** 필요한 패키지를 pip 로 받는다.

```python
check_requirements("ncnn", cmds="--no-deps")
check_requirements("pnnx==20260526")
```

그런데 차량의
[`constraints.txt`](https://github.com/physicar-ai/physicar-ros/blob/main/deploy/real/etc/pip/constraints.txt)
에는 `ncnn` 은 있고 **`pnnx` 는 없다.**

정리하면 이렇다.

| | 차량에서 가능? |
|---|---|
| NCNN 모델 **실행** | ✅ `ncnn` 설치돼 있음 |
| NCNN 모델 **생성(export)** | ❌ `pnnx` 없음 + **대회장 인터넷 없음** |

**그래서 내보내기는 반드시 대회 전에 노트북에서 끝내고, 만들어진 디렉터리를 파일로 들고
가야 한다.** 이걸 대회 당일에 발견하면 손 쓸 방법이 없다.

버전도 `pnnx==20260526` 으로 못 박혀 있다. 주석에 최신 버전(20260704)에 추론 중
segfault 버그가 있어서 고정했다고 적혀 있다. 임의로 올리지 말자.

---

## 4. 그래서 지금 뭘 하면 되나

우선순위대로다.

### ① NCNN 내보내기 게이트 (지금 바로, 데이터 불필요)

**데이터셋이 전혀 없어도 지금 당장 할 수 있고, 우리 배포 리스크 중 제일 큰 걸 미리 죽인다.**

```bash
pip install ultralytics
yolo export model=../models/pretrained/yolo26n.pt format=ncnn imgsz=320
```

확인할 것:

- [ ] `pnnx` 가 정상적으로 받아지는가
- [ ] `yolo26n_ncnn_model/` 이 생기고 안에 `model.ncnn.param` + `model.ncnn.bin` 이 있는가
- [ ] 그 디렉터리로 추론이 되는가
      ```python
      from ultralytics import YOLO
      r = YOLO("yolo26n_ncnn_model").predict("아무_이미지.jpg")
      print(r[0].boxes)
      ```
- [ ] 디렉터리 통째로 압축해서 옮겨도 동작하는가 (오프라인 반입 예행연습)

**막히면 그 로그가 제일 중요한 정보다.** 학습을 아무리 잘해도 여기서 막히면 못 쓴다.

### ② bag 수집 돌려보기 (S2 — 도구는 만들어져 있다)

`sim_truth_publisher` 와 `record_session.sh` 는 이미 있다. 쓰는 법은
[perception-workflow.md](./perception-workflow.md#수집-세션-s2) 를 본다.

지금 필요한 건 **시나리오 다양성**이다. 예선 콘 배치 그대로만 모으면 그 배치에 과적합된다.
본선 콘 위치는 08-27 에 랜덤으로 공개되므로, 콘을 옮겨가며 모아야 한다.

```bash
# 콘은 movable 이라 pose 를 바꿀 수 있다
curl -X POST http://localhost/sim/api/pose -d '{"name":"cone1","x":..,"y":..}'
```

수집 축: 콘 배치, 접근 각도, 차량의 도로 내 횡방향 위치, 직선/곡선, 신호 상태.

### ③ 검출 모델 학습 (콘 + 신호등 하우징)

라벨이 준비되면 시작한다. 이 모델은 **어떤 구성으로 가든 반드시 필요해서 절대 버려지지
않는다.** 도로를 CV 로 하든 학습으로 하든, 콘과 신호등은 검출 모델이 담당한다.

```bash
yolo detect train model=../models/pretrained/yolo26n.pt data=우리_데이터.yaml imgsz=320 epochs=100
```

RTX 4060 Ti 에서 2000 장이면 20분 정도다.

---

## 4.5 학습 전에 라벨을 걸러야 한다 (먼 거리 박스)

투영 자동 라벨은 **눈에 보이든 안 보이든 기하학적으로 화면 안이면** 박스를 만든다. 그래서
트랙 반대편 콘까지 1~2 px 박스로 라벨이 붙는다. 2026-08-21 수집분(5 세션 4164 프레임,
8149 박스) 실측:

| 클래스 | 개수 | 폭 median | 높이 median | 최소 |
|---|---|---|---|---|
| cone | 6629 | 18.9 px | 27.3 px | 0.4 px |
| traffic_light | 1520 | 7.5 px | 10.8 px | 1.6 px |

1~3 px 박스는 사람도 못 맞힌다. 그런 걸 정답이라고 주면 모델은 "배경 무늬 = 콘"을 배우고
오검출이 늘어난다. 그래서 학습 세트를 만들 때 걸러낸다.

**기준은 픽셀이 아니라 거리로 잡는다.** 핀홀 모델 `h_px = fx × 실제높이 / 거리` 로 환산하면
같은 픽셀 크기가 클래스마다 다른 거리를 뜻한다 — 신호등은 실물이 0.08 × 0.1415 m,
콘은 0.18 × 0.18 × 0.38 m 다(`config/world/<world_id>/objects.json`). 콘 기준 8 px 을
신호등에 그대로 쓰면 **신호등 절반이 날아간다.** 시뮬(`camera_projection.FX` = 201.4) 기준:

| 거리 | cone 높이 | traffic_light 높이 |
|---|---|---|
| 3 m | 25.5 px | 9.5 px |
| 5 m | 15.3 px | 5.7 px |
| 6 m | 12.7 px | 4.7 px |
| 8 m | 9.6 px | 3.6 px |

기본값은 **콘 6 m, 신호등 5 m** 다. 이 기준으로 8149 박스 중 83.4% 가 남고, far 8.0% ·
tiny 6.5% · clipped(화면 경계에서 잘림) 2.2% 가 빠진다. 박스가 다 빠진 프레임(16.5%)은
빈 라벨로 남긴다 — YOLO 의 정상적인 negative sample 이고 오검출을 줄인다.

```bash
# 기준을 바꿔 보며 통계만 확인
python3 tools/perception/dataset/filter_labels.py --dry-run --cone-max-distance 8

# 학습 세트 생성 → data/training/<이름>/ (이미지는 하드링크, 용량 추가 없음)
# 현재 쓰는 세트는 cones_v12 다 — 학습 runbook 맨 앞 "현재 상태" 참고
python3 tools/perception/dataset/filter_labels.py --name cones_v12 --light-max-distance 2.0
```

판정 로직은 [`filter_labels.py`](../tools/perception/dataset/filter_labels.py) 의 순수 함수
`should_keep()` 이고 단위 테스트 18개가 붙어 있다. **실차로 넘어가면 `FX` 를 261.559 로
바꿔야 한다** — 같은 픽셀 크기가 실차에서는 더 먼 거리를 뜻한다.

## 4.6 조도 다양성은 시뮬에서 못 얻는다 (증강으로 얻는다)

웹 UI 의 Brightness 슬라이더(`/sim/api/brightness`)로 조도를 바꿔 수집해도 **bag 에는 아무
차이가 없다.** 2026-08-21 실측 — 슬라이더를 0.2 → 2.0 으로 옮기며 ROS 카메라 프레임의 평균
밝기를 재면 전부 147.48 (편차 0.00) 이다. 그렇게 모은 5 세션도 평균 111~115 로 사실상 동일했다.

이유는 주최측 코드에 적혀 있다.

> The gz sensor render scene ignores runtime light changes (verified: even deleting the sun
> leaves the camera image untouched) ... the web viewer scales its lights, and the webserver
> scales the camera frames  — `sim_api.py`

즉 슬라이더는 **표현 계층**이다. 웹 뷰어와 웹서버가 내보내는 JPEG 에만
`ImageEnhance.Brightness(img).enhance(f)` 로 곱해지고, ROS 토픽은 원본 그대로다. 우리 인지
노드는 ROS 토픽을 보므로 평가 중에도 슬라이더는 무관하다.

**그래서 조도 대응은 학습 증강으로 한다.** 플랫폼이 하는 것도 픽셀 곱이라 수학적으로 같다.

* ultralytics 는 기본으로 HSV value 증강(`hsv_v=0.4`)을 쓴다 — 밝기 흔들기가 이미 들어간다.
  세게 주려면 `hsv_v` 를 올리거나 `augment` 설정을 조정한다.
* 굳이 파일로 만들고 싶으면 같은 연산을 오프라인에서 적용하면 된다(라벨은 그대로 쓴다).

  ```python
  from PIL import Image, ImageEnhance
  ImageEnhance.Brightness(Image.open(src).convert("RGB")).enhance(0.5).save(dst)
  ```

실차(08-25~)에서는 조도가 진짜로 변하고 **AWB 도 켜져 있어** 색이 시간가변이다. 증강을
넉넉히 주는 편이 안전하다.

구체적인 권장값(`hsv_v=0.8` 등)과 근거, 플랫폼 연산과의 등가성 실측, 조도 스윕 평가 절차는
[perception-training-runbook.md](./perception-training-runbook.md) §1~§3 에 있다.

## 5. 용어 한 줄 정리

| 용어 | 뜻 |
|---|---|
| 가중치 (weights) | 학습으로 얻은 숫자 뭉치. 모델의 "지식" |
| `.pt` | PyTorch 형식의 가중치 파일 |
| 사전학습 (pretrained) | 대규모 데이터로 미리 학습된 상태. 우리 학습의 출발점 |
| fine-tuning | 사전학습 모델을 우리 데이터로 조금 더 학습시키는 것 |
| 추론 (inference) | 학습된 모델로 실제 예측하는 것 |
| export / 내보내기 | 다른 실행 엔진이 읽을 형식으로 번역하는 것 |
| NCNN | Tencent 의 ARM CPU 용 추론 전용 엔진 |
| PNNX | PyTorch → NCNN 변환기 |
| imgsz | 모델에 넣는 이미지 크기. 작을수록 빠르고 부정확 |
| bag | ROS 의 다중 토픽 녹화 형식 |
