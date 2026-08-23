# World ground truth

시뮬레이터에서 조회한 월드 기하 원본이다. **작고 버전 관리가 필요한 참조 데이터**이므로
`data/`(수집 실체, Git 제외)가 아니라 여기에 둔다 — 월드 정답 기하는 코드처럼 추적한다.

## 디렉터리 규칙

```text
config/world/<world_id>/
├── world.json     GET /sim/api/world    — world_id·rev·display·track(route+bounds)·objects·evaluation
├── route.json     GET /sim/api/route    — waypoints / inner / outer  (도로 경계 정답)
├── objects.json   GET /sim/api/objects  — 콘·신호등·벽의 origin/current/size
└── bounds.json    GET /sim/api/bounds   — 트랙 bounding box
```

**디렉터리 이름은 반드시 `world_id`로 한다.** 연습 월드와 대회 월드는 트랙 길이·도로폭·
콘 크기가 모두 달라서, 어느 월드에서 나온 수치인지 이름만으로 구분되지 않으면 분석이 통째로
틀어진다(실제로 한 번 발생했다).

## 등록된 월드

| world_id | display | 용도 | 비고 |
|---|---|---|---|
| `71e69ee938032295503bfed557fde18c` | `AMET 2026` | **대회용** | `evaluation: true`. 센터라인 30.505 m, 도로폭 0.700~0.875 m, 콘 `0.18×0.18×0.38` 6개 |
| `e09090b056ef1f90f845419690065271` | `대회연습` | 연습용 | 미보관. 센터라인 35.558 m, 도로폭 0.900~1.346 m, 콘 `0.135×0.135×0.23` |

World ID 원본은 로컬 접근정보 문서에서 관리하며 이 저장소에 실제 값을 중복 기록하지 않는다.

## 갱신 방법

시뮬레이터 워크스페이스에서:

```bash
WID=$(curl -s http://localhost/sim/api/world | python3 -c 'import sys,json;print(json.load(sys.stdin)["world_id"])')
mkdir -p config/world/$WID
for ep in world route objects bounds; do
  curl -s http://localhost/sim/api/$ep > config/world/$WID/$ep.json
done
```

`objects.json`의 `current`는 라이브 pose라 물리 정착으로 1e-6 수준 흔들린다. 의미 있는 변경은
`origin`이 바뀌었을 때뿐이다. 콘은 `movable: true`라 주행 중 밀릴 수 있으므로, 자동 라벨 생성은
시작 시점의 스냅샷이 아니라 **프레임과 같은 시각의 `current`** 를 써야 한다.

## 콘 배치는 공식이 있다

대회 월드 기본 6개는 전부 같은 규칙으로 놓여 있다 — **좁은 쪽 여유 0.077~0.084 m(통과 불가)
/ 넓은 쪽 0.436~0.443 m**, 즉 횡오프셋 ±0.18 m 로 치우친 단독 콘이다. 수집용으로 재배치할
때 이 난이도를 유지하려면 좌표를 그대로 옮기지 말고 **좁은 쪽 여유를 0.080 m 로 고정**하는
식으로 계산한다(도로 반폭이 구간마다 0.350~0.4375 로 다르다). 공식·주의점·원복 방법은
[s2-runbook §9.2](../../docs/perception-s2-runbook.md).

라벨 박스는 콘의 **collision(직육면체)** 기준이라 눈에 보이는 **원뿔** 실루엣보다 크다 —
0.8 m 에서 폭 1.21~1.25배, 3 m 에서 1.04배. 근거리 라벨을 조이려면 원뿔로 투영한다
(s2-runbook §9.1).
