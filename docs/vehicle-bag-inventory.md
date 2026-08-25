# 실차 bag 목록과 사용 가능 여부 (2026-08-25 수집)

## ⚠️ BEV 평가에 쓰면 안 되는 bag

**세 세션이 카메라 틸트 0 도로 수집됐다.** 카메라가 정면을 보면 지면 투영이 통째로
다른 기하가 된다 — 그 bag 으로 BEV 파라미터를 맞추면 **틀린 값에 맞추게 된다.**

| 세션 | 틸트 실측 | 판정 |
|---|---:|---|
| `20260825_142020_practice1` | **+0.00°** | ❌ BEV 평가 금지 |
| `20260825_142259_practice2` | **+0.00°** | ❌ BEV 평가 금지 |
| `20260825_142506_practice3` | **+0.00°** | ❌ BEV 평가 금지 |

검출(콘·신호등)처럼 지면 기하를 안 쓰는 용도라면 써도 된다. **BEV·경로·보정에만
쓰지 않는다.**

## 정상 bag

| 세션 | 틸트 실측 |
|---|---:|
| `20260825_113518_practice1` | −15.01° |
| `20260825_114024_practice2` | −15.01° |
| `20260825_114331_practice3_traffic light` | −15.01° |
| `20260825_142716_practice4` | −15.01° |
| `20260825_142926_practice5` | −15.01° |
| `20260825_170602` | −15.00° |
| `20260825_171039` | −15.00° |
| `20260825_171204` | −15.00° |
| `20260825_171345` | −15.00° |

카메라 보정(fx 261.559 / pitch 15°)은 **`20260825_171345`** 로 잡았다 — 위 표에서
정상으로 확인된 세션이다. 이 세션은 전 구간 영상도 있다
(`data/review/20260826_road_paths/7_full_lap_video_v2/`) — 보정을 잡은 bag 이
한 바퀴 내내 어떻게 나오는지가 가장 직접적인 검증이다.

## 어떻게 판별하나

`meta.json` 을 믿지 않는다 — 설정값이지 실측이 아니고, 일부 세션은 비어 있다.
bag 의 `/joint_states` 에서 `camera_tilt_joint` 를 직접 읽는다.

```bash
python3 - <<'PY'
import sys, math, statistics
sys.path.insert(0, "tools/perception/dataset")
from bag_reader import open_bag
values = []
with open_bag("data/sessions/<세션>/bag") as bag:
    for _t, m, _ns in bag.messages(["/joint_states"]):
        if "camera_tilt_joint" in m.name:
            values.append(m.position[list(m.name).index("camera_tilt_joint")])
        if len(values) >= 400:
            break
print(f"{math.degrees(statistics.median(values)):+.2f} deg")
PY
```

시각화 도구는 이 검사를 **자동으로** 한다. 15° 에서 1.5° 넘게 벗어나면 거부하고,
정말 봐야 하면 `--allow-any-tilt` 를 줘야 한다.

```
$ python3 tools/perception/dataset/render_road_paths_review.py --bag …142020_practice1/bag …
거부: 이 bag 의 카메라 하향각이 0.00 deg 다 (기대 15.0 deg).
  틸트가 틀린 채 수집된 bag 으로 BEV 를 맞추면 틀린 값에 맞추게 된다.
```

## 재발 방지

`record_vehicle_session.sh` 는 `camera_pose_hold` 를 자동으로 띄우고 **자세 정합을
확인한 뒤에만** 녹화를 시작한다. 위 세 세션은 그 절차 이전에 수집된 것으로 보인다.
앞으로는 그 스크립트로만 수집한다.
