# data/ — 데이터 실체는 전부 여기

`2026-AMET` 안에서 **데이터가 저장되는 곳은 이 폴더뿐**이다. 예전에는 `collected_data/`,
`~/amet_sessions`, 세션별 `dataset/` 이 흩어져 있어서 "내 데이터가 어디 갔지"가 반복됐다.
도구들의 기본 출력 경로를 여기로 모았다.

## 하위 폴더

| 경로 | 무엇이 들어오나 | 만드는 도구 |
|---|---|---|
| `data/sessions/<날짜_시각_태그>/` | 녹화 원본 `bag/`, `meta.json`, `topics.txt`, 그리고 그 세션의 자동 라벨 `dataset/` | [`record_session.sh`](../tools/perception/data_collection/record_session.sh) → [`generate_labels.py`](../tools/perception/dataset/generate_labels.py) |
| `data/captures/` | 영상(`*.mp4`)과 프레임 캡처 | [`collect_video.py`](../tools/perception/data_collection/collect_video.py), [`collect_frames.py`](../tools/perception/data_collection/collect_frames.py) |
| `data/training/<이름>/` | 여러 세션을 합치고 필터링한 **학습용 세트** | [`filter_labels.py`](../tools/perception/dataset/filter_labels.py) |
| `data/exports/` | 로컬 PC 로 내보낼 압축 파일 | 사람이 `tar` 로 만든다 |

세션 안에 `bag` 과 `dataset` 을 같이 두는 이유: 라벨이 어느 bag·어느 코드에서 나왔는지
붙어 있어야 재현이 된다. 학습용으로 **합친** 세트만 `data/training/` 으로 뺀다.

## Git 에 올라가는 것 / 안 올라가는 것

`.gitignore` 가 `data/**` 를 제외하고 이 README 만 추적한다. **데이터 파일은 절대 커밋하지
않는다.** 대신 목록(카탈로그)만 추적한다.

| 파일 | 역할 |
|---|---|
| `datasets/manifest.yaml` | 어떤 수집본·라벨셋이 있고, 어느 커밋·조건으로 만들었는지 |
| `models/manifest.yaml` | 모델 버전·형식·checksum |

경로는 항상 **레포 상대경로**(`data/sessions/...`)로 기록한다. 절대경로로 남기면 사람마다
홈 디렉터리가 달라 목록이 쓸모없어진다.

### 라벨/수집을 돌렸으면 매니페스트를 바로 커밋한다

`generate_labels.py` 와 `collect_*.py` 는 실행할 때마다 `datasets/manifest.yaml` 에 한 줄을
추가한다. 이 파일은 **Git 추적 대상**이라, 커밋하지 않고 두면 다음 사람이

```
error: cannot pull with rebase: You have unstaged changes.
```

로 막힌다. 그래서 실행 직후:

```bash
git add datasets/manifest.yaml && git commit -m "data: 수집본 등록" && git push
```

두 사람이 동시에 수집해도 `.gitattributes` 의 `merge=union` 이 양쪽 항목을 모두 살린다.

## 저장 위치 바꾸기

세션 루트만 환경변수로 바꿀 수 있다(디스크가 부족할 때 등).

```bash
AMET_SESSION_ROOT=/mnt/big/sessions ./tools/perception/data_collection/record_session.sh
```

기본값은 `<레포>/data/sessions` 다. 예전 기본값 `~/amet_sessions` 는 이 폴더로 가는
심볼릭 링크로 남겨 뒀다 — 구버전 스크립트로 녹화해도 데이터는 여기 들어온다.

## 로컬 PC 로 꺼내기

이 컨테이너에서 학습까지 돌리기엔 사용량이 부족하다. 학습에 필요한 것은 이미지와 라벨뿐이니
`bag` 은 빼고 묶는다. 받은 뒤의 절차(분할·조도 증강·평가)는
[../docs/perception-training-runbook.md](../docs/perception-training-runbook.md).

```bash
cd data/sessions
tar -cf ../exports/amet_labels_$(date +%Y%m%d).tar */dataset */meta.json
```

`data/exports/` 는 `physicar_ws` 안이라 **VS Code 탐색기에 보인다** — 우클릭 → Download.
용량이 커서 브라우저 다운로드가 끊기면 주최측 nginx 의 학생용 포트(5000)를 쓴다.

```bash
cd ~/physicar_ws && python3 -m http.server 5000   # 접속 주소 뒤에 /myapp/ 를 붙여 접속
```

끝나면 Ctrl-C. URL 을 아는 사람은 파일을 볼 수 있다.

## 주의

- **`git clean -xdf` 를 이 레포에서 돌리면 `data/` 가 통째로 지워진다.** ignore 대상이기 때문이다.
  대회 전에는 `data/exports/` 를 로컬에 한 번 내려두는 편이 안전하다.
- 컨테이너의 `/home/physicar` 는 overlay 라 재생성 시 사라질 수 있다. `physicar_ws` 는 별도
  마운트라 남는다 — 그래서 데이터를 레포 안(`physicar_ws/2026-AMET/data`)에 둔다.
- 매니페스트에 적혀 있는데 파일이 없어진 항목이 있을 수 있다. 확인:

```bash
python3 - <<'PY'
import yaml, pathlib
for e in yaml.safe_load(open("datasets/manifest.yaml"))["datasets"]:
    p = pathlib.Path(e.get("artifact_path", ""))
    print("O" if p.exists() else "X", e["id"], p)
PY
```
