# 검출 모델 학습 runbook (로컬 PC)

> **대상:** 코드스페이스에서 만든 자동 라벨을 받아 로컬에서 학습할 사람.
> **왜 로컬인가:** 주최측 코드스페이스는 사용량이 부족하고 GPU 가 없다. 수집·라벨링은
> 코드스페이스, 학습은 로컬 PC 로 나눈다.
>
> 배경 개념은 [perception-primer.md](./perception-primer.md), 데이터 위치 규칙은
> [../data/README.md](../data/README.md).

## 0. 가져갈 것

```
2026-AMET/data/exports/amet_dataset_20260821.tar     217 MB
```

로컬 레포에서 풀면 코드스페이스와 같은 배치가 된다.

```bash
tar -xf amet_dataset_20260821.tar -C 2026-AMET/data/
```

| 들어 있는 것 | 무엇 |
|---|---|
| `sessions/20260821_*/dataset/` | 세션별 원본 자동 라벨 (이미지 4164장 + YOLO 라벨) |
| `sessions/20260821_*/meta.json` | 월드·카메라 각도·시나리오 기록 |
| `training/cones_v1/` | 먼 박스를 걸러낸 학습 세트 (박스 6799개: cone 5832 + light 967) |

`bag` 은 들어 있지 않다. 라벨을 다시 생성해야 하면 ROS 2 가 있는 코드스페이스에서
[`generate_labels.py`](../tools/perception/dataset/generate_labels.py) 를 돌린다.

**이 데이터의 성격을 먼저 알고 시작한다.**

- 대회 월드, 카메라 tilt 15° 아래, 콘 6개 예선 배치, 시계방향 1랩 × 5 세션
- **조도는 5 세션 모두 동일하다.** 세션명의 `brightness_*` 태그는 무효다(§1 참고)
- 시점은 같은 트랙 같은 방향 5회 — 배경 다양성은 거의 없다
- 6 m(콘)·5 m(신호등) 밖 박스는 이미 제거돼 있다
  ([`filter_labels.py`](../tools/perception/dataset/filter_labels.py), primer §4.5)

## 1. 조도 증강 — 시뮬에서 못 얻는 것을 학습에서 만든다

### 1.1 왜 필요한가

시뮬에는 조도를 바꿀 방법이 없다. 웹 UI 의 Brightness 슬라이더(`/sim/api/brightness`)는
**표현 계층**이라 웹 뷰어와 웹서버가 내보내는 JPEG 에만 곱해지고, 우리가 학습·추론에 쓰는
ROS 토픽 `/camera/image_raw/compressed` 는 전혀 변하지 않는다. 주최측 주석에도
"gz sensor render scene ignores runtime light changes — 태양을 지워도 카메라 이미지는
그대로"라고 적혀 있다. 실측(2026-08-21): 슬라이더 0.2~2.0 전 구간에서 프레임 평균밝기
147.48, 편차 0.00.

그런데 **실차(08-27 주행 평가)에서는 조도가 진짜로 변한다.** 게다가 카메라는 IR-cut 없는
OV5647 에 AWB 가 켜져 있어 색까지 시간가변이다(CLAUDE.md 카메라 절). 학습 데이터가 단일
조도면 그대로 sim2real 격차가 된다. 조도 다양성은 **증강으로만** 얻을 수 있다.

### 1.2 플랫폼이 하는 연산과 정확히 같은 것을 쓴다

주최측 웹서버는 프레임에 이 연산을 한다 (`state_manager.get_camera_image`).

```python
ImageEnhance.Brightness(img.convert("RGB")).enhance(f)   # f ∈ [0.2, 2.0]
```

곧 **RGB 전 채널에 f 를 곱하는 것**이다. ultralytics(차량 고정 버전 `~=8.4`) 의 `hsv_v` 는
HSV 의 V 채널에 곱한다 — `ultralytics/data/augment.py` 의 `RandomHSV`:

```python
r = np.random.uniform(-1, 1, 3) * [hgain, sgain, vgain]   # 채널별 게인
lut_val = np.clip(x * (r[2] + 1), 0, 255)                 # V 채널 = x * (1 + r)
```

즉 `hsv_v=g` 는 **밝기 배율을 `[1-g, 1+g]` 에서 균등 추출**한다. V = max(R,G,B) 이므로
포화되지 않는 영역에서는 RGB 곱과 같은 연산이다. 실측 비교(같은 프레임, 480×360):

| 배율 f | 평균 절대차 | 최대차 | 비고 |
|---|---|---|---|
| 0.2 | 0.25 / 255 | 2 | **사실상 동일** |
| 0.5 | 0.27 / 255 | 3 | **사실상 동일** |
| 1.5 | 11.9 / 255 | 86 | 포화 영역에서 갈림 |
| 2.0 | 15.8 / 255 | 117 | 포화 영역에서 갈림 |

**어둡게 하는 쪽은 완전히 등가**다. 밝게 하는 쪽만 갈리는데, 이유는 clip 방식이다 — RGB 곱은
채널마다 따로 255 에서 잘려 흰색으로 바래고(실제 과노출과 비슷), V 스케일은 채도를 보존한 채
캡된다. 학습 증강 목적에는 둘 다 유효하고, **플랫폼과 픽셀 단위로 같아야 할 때만**(예: 웹
뷰어 화면으로 평가할 때) PIL 경로를 쓴다.

### 1.3 권장 설정

```bash
yolo detect train model=yolo26n.pt data=amet.yaml imgsz=320 epochs=100 \
     hsv_v=0.8 hsv_s=0.7 hsv_h=0.03
```

| 값 | 근거 |
|---|---|
| `hsv_v=0.8` | 배율 [0.2, 1.8] — 플랫폼 슬라이더 범위(0.2~2.0)를 거의 그대로 덮는다. 기본값 0.4 는 [0.6, 1.4] 로 좁다 |
| `hsv_s=0.7` | ultralytics 기본값. AWB 로 채도가 흔들리는 실차 대비 |
| `hsv_h=0.03` | 기본값 0.015 는 색상 ±2.7°. IR-cut 없는 센서 + AWB 라 색 틀어짐이 더 크다고 보고 ±5.4° 로 넓힌다 |

`hsv_v=1.0` 은 배율 하한이 0 (완전 검정)이라 쓰지 않는다.

### 1.4 라벨은 건드리지 않는다

밝기 변경은 **기하 불변**이다. 박스 좌표는 그대로 유효하므로 라벨 파일을 다시 만들 필요가
없다. 오프라인으로 이미지를 복제할 때도 라벨은 **같은 파일을 복사(또는 하드링크)** 하면 된다.
자동 라벨 생성 단계에서 조도 변형을 만들 이유는 없다 — 라벨은 투영 기하로만 결정된다.

## 2. 학습 시 증강 vs 오프라인 파일 생성

| | 학습 시(on-the-fly) | 오프라인 파일 생성 |
|---|---|---|
| 방법 | `hsv_v` 등 하이퍼파라미터 | 이미지를 배율별로 복제 저장 |
| 디스크 | 추가 0 | 배율 수만큼 (5배면 ~1 GB) |
| 매 epoch 다른 배율 | O (더 강한 정규화) | X (고정) |
| 재현성 | seed 의존 | 파일로 고정 |
| **권장** | **기본으로 이것** | 평가용 스윕(§3)에만 |

오프라인이 필요할 때 쓰는 스크립트. 라벨은 하드링크라 용량이 늘지 않는다.

```python
"""조도 변형 사본 생성 — 플랫폼(웹서버)과 같은 연산. 라벨은 그대로 재사용한다."""
from pathlib import Path
from PIL import Image, ImageEnhance

SRC = Path("data/training/cones_v1")
for f in (0.2, 0.5, 1.0, 1.5, 2.0):
    dst = Path(f"data/training/cones_v1_b{f}")
    (dst / "images").mkdir(parents=True, exist_ok=True)
    (dst / "labels").mkdir(parents=True, exist_ok=True)
    for img_path in sorted((SRC / "images").glob("*.jpg")):
        out = dst / "images" / img_path.name
        if f == 1.0:
            out.write_bytes(img_path.read_bytes())
        else:
            im = Image.open(img_path).convert("RGB")
            ImageEnhance.Brightness(im).enhance(f).save(out, quality=92)
        label = SRC / "labels" / f"{img_path.stem}.txt"
        target = dst / "labels" / label.name
        if not target.exists():
            target.hardlink_to(label)      # 밝기는 기하 불변 → 라벨 동일
    (dst / "classes.txt").write_text((SRC / "classes.txt").read_text())
    print(dst)
```

## 3. 조도 스윕 평가 — 학습이 끝나면 이걸 먼저 본다

단일 조도로 학습한 모델은 밝기가 바뀌면 급격히 무너질 수 있다. **val 세트를 배율별로 만들어
mAP 곡선을 그린다.** 증강이 실제로 효과가 있는지 이 표 하나로 판단한다.

```bash
# §2 스크립트로 val 을 배율별로 만든 뒤
for b in 0.2 0.5 1.0 1.5 2.0; do
  yolo detect val model=runs/detect/train/weights/best.pt data=amet_b$b.yaml
done
```

| 배율 | mAP50 (증강 없음) | mAP50 (`hsv_v=0.8`) |
|---|---|---|
| 0.2 | | |
| 0.5 | | |
| 1.0 | | |
| 1.5 | | |
| 2.0 | | |

기대: 증강 없이 학습하면 1.0 근처만 높고 양 끝에서 떨어진다. `hsv_v=0.8` 로 학습하면 곡선이
평평해져야 한다. **평평해지지 않으면 증강 설정이 실제로 안 걸린 것**이니
`runs/detect/train/args.yaml` 에서 값을 확인한다.

## 4. sim2real 격차의 나머지 항목

조도만으로 끝나지 않는다. 아래는 실차 08-25 세팅 때 재확인할 목록이다.

| 격차 | 근거 | 대응 |
|---|---|---|
| 조도·색 | AWB 켜짐, IR-cut 없음 (CLAUDE.md) | §1 증강. 실차 프레임 확보 후 재학습이 최선 |
| 렌즈 왜곡 | 시뮬은 왜곡 없는 핀홀, 실차는 광각 | 실차 프레임 소량이라도 섞는다 |
| 초점거리 | 시뮬 `FX=201.4` vs 실차 `f=261.559` | 같은 픽셀 크기가 다른 거리를 뜻한다 — `filter_labels.py` 의 `FX` 를 바꿔야 한다 |
| 모션 블러 | 시뮬 렌더는 블러 없음 | 주행 속도가 올라가면 실차에서 발생. 블러 증강 검토 |
| JPEG 압축 | 두 경로 모두 압축 이미지 | 동일 조건이라 문제 없음 |
| 배경 | 시뮬은 단일 트랙·단일 방향 5랩 | 반시계 주행, 콘 배치 변경(콘은 `movable`)으로 다양성 추가 수집 |

## 5. train/val 분할 함정 (먼저 읽는다)

4164 프레임은 **15 fps 연속 녹화**다. 인접 프레임은 거의 같은 장면이다. 실측(같은 세션):

| 프레임 간격 | 시간 | 평균 절대차 |
|---|---|---|
| 1 | 0.07 s | 8.4 / 255 |
| 5 | 0.33 s | 18.8 / 255 |
| 15 | 1.0 s | 35.2 / 255 |
| 150 | 10 s | 39.4 / 255 |

10초 떨어진 프레임(≈39)과 1초 떨어진 프레임(≈35)이 비슷하다 — 즉 **1초만 지나면 사실상
독립적인 장면**이지만, 0.1초 이내는 거의 중복이다. 프레임 단위 무작위 분할을 하면 val
프레임마다 train 에 쌍둥이가 남아 **mAP 가 부풀려진다.**

- 권장: **연속 시간 블록 단위 분할.** 세션마다 뒤쪽 20% 구간을 통째로 val 로 뺀다.
- 또는 세션 1개를 통째로 val 로 뺀다(단, 5 세션이 같은 루트·같은 조도라 난이도는 낮다).
- 어느 쪽이든 val 은 **같은 트랙**이다. 이 숫자를 일반화 성능으로 과신하지 않는다 —
  진짜 검증은 실차 프레임이다.

## 6. 학습 설정 체크리스트

- [ ] `imgsz` — 입력은 480×360 이다. 320 으로 시작한다. 프레임 예산이 **66.7 ms**(15 fps 고정)
      이므로 그보다 빠른 추론은 이득이 없다
- [ ] 모델 크기 — 차량은 CPU 추론(`torch~=2.11` CPU)이다. `n` 급에서 시작한다
- [ ] `hsv_v=0.8` 이 `args.yaml` 에 실제로 들어갔는지 확인
- [ ] 클래스는 `cone`, `traffic_light` 두 개 (`data/training/cones_v1/classes.txt`)
- [ ] **NCNN export 게이트를 학습 전에 통과시켜 둔다** — `pnnx` 는 차량에 없고 대회장에는
      인터넷이 없다. export 는 노트북에서 끝내고 산출 디렉터리를 파일로 반입한다
      (primer §3, §4 ①)
- [ ] 학습 산출물은 Git 에 넣지 않는다. `models/manifest.yaml` 에 버전·checksum 만 기록한다

## 7. 다음 작업

- [ ] tar 를 로컬로 내려 `data/` 에 풀기
- [ ] train/val 분할 스크립트 (§5 — 시간 블록 단위) → `tools/perception/dataset/`
- [ ] `amet.yaml` (ultralytics 데이터 설정) 작성
- [ ] 베이스라인 학습 (증강 기본값) → 조도 스윕 평가 → 표 채우기
- [ ] `hsv_v=0.8` 학습 → 같은 스윕으로 비교
- [ ] NCNN export 게이트 통과 확인
- [ ] 학습 진입점을 `tools/perception/training/<candidate>/` 에 커밋
      ([perception-workflow.md](./perception-workflow.md) 디렉터리 규칙)
- [ ] 반시계 주행·콘 배치 변경으로 배경 다양성 추가 수집 (코드스페이스)
