# data/ — 데이터는 전부 여기

`2026-AMET` 안에서 **데이터와 관련된 것은 이 폴더 하나**다. 예전에는 `collected_data/`,
`~/amet_sessions`, `datasets/`, `test_data/` 가 흩어져 있어서 "내 데이터가 어디 갔지"와
"`data` 랑 `datasets` 랑 `test_data` 는 뭐가 다르지"가 반복됐다. 2026-08-22 에 하나로 모았다.

## 구조

| 경로 | 무엇이 들어오나 | Git |
|---|---|---|
| `data/manifest.yaml` | **목록(장부)** — 어떤 수집본·라벨셋이 있고 어느 커밋·조건으로 만들었나 | **추적** |
| `data/README.md` | 이 규칙 | **추적** |
| `data/fixtures/` | 코드 테스트용 **작은 입력** (프레임 몇 장, 잘라낸 bag 조각 수준) | **추적** |
| `data/sessions/<날짜_시각_태그>/` | 녹화 원본 `bag/`, `meta.json`, `topics.txt`, 그 세션의 자동 라벨 `dataset/` | 제외 |
| `data/captures/` | 영상(`*.mp4`)과 프레임 캡처 | 제외 |
| `data/training/<이름>/` | 여러 세션을 합치고 필터링한 **학습 세트** | 제외 |
| `data/exports/` | 로컬 PC 로 내보낼 압축 파일 | 제외 |

## 실차 bag 임시 녹화

실차에서 공식 입력 토픽(카메라, LiDAR, odometry, 제어 명령)과 그 위에서 도는 인지·경로계획
출력까지 bag 으로 저장한다. 도구는
[`record_vehicle_session.sh`](../tools/perception/vehicle_logging/record_vehicle_session.sh) 다
(`record_vehicle_bag.sh` 는 옛 버전 — 화이트리스트 방식이라 인지 쪽에서 토픽 이름을 바꾸면
녹화 목록도 같이 고쳐야 했다. 지금은 쓰지 않는다).

### 실행 명령

프로젝트 루트에서 다음 명령을 그대로 실행한다.

```bash
cd ~/physicar_ws/2026-AMET
source /opt/ros/jazzy/setup.bash
source install/setup.bash

LOCATION=coex SCENARIO="차로 추종, 낮" TAG=lane_follow \
  ./tools/perception/vehicle_logging/record_vehicle_session.sh
```

인자는 위치 인자가 아니라 **환경변수**로 넘긴다.

| 환경변수 | 의미 | 예시 |
|---|---|---|
| `LOCATION` | 데이터를 수집한 장소 (펜스 유무가 달라 시나리오가 갈린다) | `coex`, `space_share` |
| `SCENARIO` | 시나리오 메모 | `"콘 6개 예선배치, 출발선 30초 정지"` |
| `TAG` | 세션 폴더명에 덧붙일 짧은 태그 | `lane_follow`, `night`, `curve` |
| `NOTES` | 자유 메모 | — |
| `EXCLUDE_TOPICS` | 기본 제외 목록에 덧붙여 더 뺄 토픽 (공백 구분) | `"/camera/camera_info /diagnostics"` |

세션 폴더명은 `YYYYMMDD_HHMMSS<_TAG>` 형태다(예: `20260825_143022_lane_follow`).
`LOCATION`/`SCENARIO`/`NOTES`는 `meta.json` 에 기록되고, take 번호 자동 부여는 하지 않는다
— 같은 조건을 여러 번 찍고 싶으면 `TAG` 를 `lane_follow_1`, `lane_follow_2` 처럼 직접 구분한다.
녹화는 `Ctrl+C`로 종료한다.

토픽은 화이트리스트가 아니라 **`ros2 bag record -a`(전체 토픽)** 로 받는다 — 인지·경로계획
쪽에서 토픽 이름을 바꾸거나 새 디버그 토픽을 추가해도 이 스크립트를 고칠 필요가 없고,
녹화 도중 새로 뜨는 토픽도 계속 잡힌다. 기본으로 빼는 건 원본 대비 불필요하게 커지는 것뿐이다.

```text
/camera/image_raw     compressed 본이 따로 있어 raw 까지 받으면 용량만 두 배다
/rosout                사람이 읽는 로그 텍스트
/parameter_events      파라미터 변경 이벤트
```

더 빼고 싶은 토픽이 있으면 `EXCLUDE_TOPICS` 에 공백으로 이어 적는다. 반대로 특정 토픽만
디버그용으로 짧게 받고 싶을 때는 `ros2 bag record` 를 직접 쓴다.

```bash
ros2 bag record \
  -o data/sessions/$(date +%Y%m%d_%H%M%S)_vehicle_debug/bag \
  /camera/image_raw/compressed \
  /scan_filtered \
  /odom \
  /cmd_vel \
  /amet/perception/state
```

녹화 결과는 다음 명령으로 확인하거나 재생한다.

```bash
ros2 bag info data/sessions/<세션명>/bag
ros2 bag play data/sessions/<세션명>/bag
```

만드는 도구는 각각 [`record_session.sh`](../tools/perception/data_collection/record_session.sh) →
[`generate_labels.py`](../tools/perception/dataset/generate_labels.py) →
[`filter_labels.py`](../tools/perception/dataset/filter_labels.py) 이고,
`captures/` 는 [`collect_video.py`](../tools/perception/data_collection/collect_video.py) /
[`collect_frames.py`](../tools/perception/data_collection/collect_frames.py) 가 채운다.

도로 semantic 학습은 별도 겹침 layer를 보존한다.
[`generate_road_labels.py`](../tools/perception/dataset/generate_road_labels.py) →
[`build_road_sem_dataset.py`](../tools/perception/dataset/build_road_sem_dataset.py) 순서이며,
라벨 정의·검수·실차 반복은
[`perception-road-sem-runbook.md`](../docs/perception-road-sem-runbook.md)가 정본이다.

세션 안에 `bag` 과 `dataset` 을 같이 두는 이유: 라벨이 어느 bag·어느 코드에서 나왔는지 붙어
있어야 재현이 된다. 학습용으로 **합친** 세트만 `data/training/` 으로 뺀다.

### 세 가지를 구분한다

- **실체** (`sessions/`, `captures/`, `training/`, `exports/`) — 크고 재생성 가능하다. Git 에 넣지 않는다.
- **목록** (`manifest.yaml`) — 작고 사람이 읽는다. 이것만 추적해서 "무엇이 있는지"를 공유한다.
- **fixture** (`fixtures/`) — 테스트가 읽는 작은 입력. 데이터 저장소가 아니다. 수집본을 여기 넣지 않는다.

`.gitignore` 는 `data/**` 를 제외하고 위 세 갈래 중 추적 대상만 되살린다. 그래서 **새 폴더를
만들면 기본이 "제외"** 다 — 데이터가 실수로 커밋되는 방향으로는 틀리지 않는다.

모델 산출물은 데이터가 아니라 `models/`에 두며, 공유 대상으로 선택한 소형 가중치와
`models/manifest.yaml`을 함께 추적한다(`models/README.md`).

> **왜 `data/full/` 같은 하위 경계를 두지 않았나** (2026-08-22 검토)
> "제외 대상을 한 폴더 아래로 모으면 ignore 규칙이 한 줄"이라는 장점은 있다. 하지만 그러려면
> `data/sessions/...` 같은 경로가 전부 한 단계 깊어진다 — 코드·문서 71곳, 매니페스트에 기록된
> 경로 28건, 팀원 로컬 스크립트와 이미 내려받은 tar 의 압축 해제 경로까지 바뀐다. 대회
> 직전(08-25~27)에 그 비용을 낼 이유가 없어서, **최상위만 합치고 하위 경로는 그대로** 뒀다.
> 대회 후에 정리하고 싶으면 10분이면 되는 작업이다.

## 라벨/수집을 돌렸으면 매니페스트를 바로 커밋한다

`generate_labels.py` 와 `collect_*.py` 는 실행할 때마다 `data/manifest.yaml` 에 항목을
기록한다. 같은 `id`의 재생성 산출물은 기존 항목을 최신 내용으로 교체한다. 이 파일은
**Git 추적 대상**이라, 커밋하지 않고 두면 다음 사람이

```
error: cannot pull with rebase: You have unstaged changes.
```

로 막힌다. 그래서 실행 직후:

```bash
git add data/manifest.yaml && git commit -m "data: 수집본 등록" && git push
```

두 사람이 동시에 수집해도 `.gitattributes` 의 `merge=union` 이 양쪽 항목을 모두 살린다.
경로는 항상 **레포 상대경로**(`data/sessions/...`)로 기록한다 — 절대경로로 남기면 사람마다
홈 디렉터리가 달라 목록이 쓸모없어진다.

## 저장 위치 바꾸기

세션 루트만 환경변수로 바꿀 수 있다(디스크가 부족할 때 등).

```bash
AMET_SESSION_ROOT=/mnt/big/sessions ./tools/perception/data_collection/record_session.sh
```

기본값은 `<레포>/data/sessions` 다. **이 변수를 셸이나 `~/.bashrc` 에 남겨 두면 녹화가 레포
밖으로 새어 나간다** — 실제로 두 번 그랬다. 기본값을 쓰는 게 안전하다.

## 로컬 PC 로 꺼내기

이 컨테이너에서 학습까지 돌리기엔 사용량이 부족하다. 받은 뒤의 절차(분할·조도 증강·평가)는
[../docs/perception-training-runbook.md](../docs/perception-training-runbook.md).

**기본은 `bag` 을 내보내는 것이다** (2026-08-23 에 방침을 되돌렸다 — 근거는 runbook §11).
학습 PC 에 ROS 가 없어도 `pip install rosbags` 로 bag 을 읽을 수 있고, `generate_labels.py`
가 이미지를 **재인코딩 없이 원본 바이트로** 꺼내므로 bag 만 있으면 이미지·라벨은 로컬에서
그대로 만들어진다(실측: 바이트 단위 동일, 626 프레임 2초). bag 을 보내면 `/scan_filtered`,
`/odom`, `/imu` 까지 딸려와 LiDAR·주행 분석도 로컬에서 된다.

```bash
cd data && tar -cf exports/amet_bags_$(date +%Y%m%d).tar \
  sessions/*/bag sessions/*/meta.json sessions/*/topics.txt
```

세션이 늘어나면 **새로 녹화한 것만** 묶는 편이 낫다(이미 내려받은 것을 또 받지 않는다).

| 압축 | 담긴 세션 | 크기 |
|---|---|---:|
| `amet_bags_20260823.tar` | 08-21 조도 5 + 08-22 정지/오프셋 3 (13 토픽) | 634 MB |
| `amet_bags_20260823_detector_v12.tar` | 08-23 v12 손주행 4 (**18 토픽** — 검출기 출력 포함) | 789 MB |

**옮기기 전에 세션이 쓸 만한지 확인한다** — 프레임 수만 정상인데 반 바퀴만 돈 세션이 있다.

```bash
python3 tools/perception/data_collection/session_report.py data/sessions/<세션>
```

받은 뒤 로컬에서:

```bash
tar -xf amet_bags_20260823.tar -C 2026-AMET/data/
pip install rosbags
for s in data/sessions/*/; do python3 tools/perception/dataset/generate_labels.py "$s"; done
python3 tools/perception/dataset/filter_labels.py --name cones_local
```

이미지·라벨만 급히 필요할 때(예: 재유도 없이 바로 학습)는 데이터셋만 묶어도 된다.

```bash
cd data && tar -cf exports/amet_dataset_$(date +%Y%m%d).tar --exclude='overlays' \
  sessions/*/dataset sessions/*/meta.json training/<학습세트이름>
```

학습 세트를 여러 개 넣어도 된다 — 이미지가 세션 원본과 **하드링크**로 이어져 있어서 GNU tar
가 두 번째부터는 링크로만 기록한다(실측: 8 세션 + 학습 세트 2개 = 501 MB, 세트 하나만 넣은
것과 3 MB 차이). 오버레이는 재생성 가능하니 제외한다.

`data/exports/` 는 `physicar_ws` 안이라 **VS Code 탐색기에 보인다** — 우클릭 → Download.
용량이 커서 브라우저 다운로드가 끊기면 주최측 nginx 의 학생용 포트(5000)를 쓴다.

```bash
cd ~/physicar_ws && python3 -m http.server 5000   # 접속 주소 뒤에 /myapp/ 를 붙여 접속
```

끝나면 Ctrl-C. URL 을 아는 사람은 파일을 볼 수 있다.

## 주의

- **`git clean -xdf` 를 이 레포에서 돌리면 `data/` 의 실체가 통째로 지워진다.** ignore 대상이기
  때문이다. 대회 전에는 `data/exports/` 를 로컬에 한 번 내려두는 편이 안전하다.
- 컨테이너의 `/home/physicar` 는 overlay 라 재생성 시 사라질 수 있다. `physicar_ws` 는 별도
  마운트라 남는다 — 그래서 데이터를 레포 안(`physicar_ws/2026-AMET/data`)에 둔다.
- **라벨을 만들면 학습 전에 S4 오버레이를 먼저 본다** (`overlay_labels.py`). mAP 는 train 과
  val 이 같이 틀리면 정상으로 보인다 — 2026-08-21 에 신호등 라벨이 밀린 채 학습이 끝난 뒤에야
  발견했다.
- 매니페스트에 적혀 있는데 파일이 없어진 항목이 있을 수 있다. 확인:

```bash
python3 - <<'PY'
import yaml, pathlib
for e in yaml.safe_load(open("data/manifest.yaml"))["datasets"]:
    p = pathlib.Path(e.get("artifact_path", ""))
    print("O" if p.exists() else "X", e["id"], p)
PY
```

## `review/` — 검토용 렌더

`review/<날짜>_<주제>/` 에 시각화 결과를 모은다. 예: `review/20260826_road_paths/`.

렌더는 재생성 가능한 산출물이라 커밋하지 않는다(`data/**` 가 이미 gitignore 다).
대신 **어떤 bag·모델·파라미터로 만들었는지**를 그 폴더의 `README.md` 에 적는다 —
그게 없으면 몇 시간 뒤에 자기가 만든 그림도 해석하지 못한다.

같은 대상을 여러 번 그릴 때는 **단계마다 폴더를 나누고 번호를 붙인다**
(`1_no_calibration`, `2_intrinsics_only`, ...). 무엇이 무엇을 고쳤는지가 남는다.

도구 기본 출력이 이 규칙을 따른다:

```bash
python3 tools/perception/dataset/render_road_paths_review.py --bag … --model …
#  -> data/review/<오늘>_road_paths/
```

