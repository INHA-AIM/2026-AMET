# 실차 첫날 점검표 (2026-08-25)

> **쓰는 법:** 위에서부터 순서대로. 각 항목은 **명령 → 판정 → 실패 시 조치 → 적용 위치** 다.
> 값을 바꾸면 그 자리에서 파일에 적고 커밋한다 — 기억에 남기지 않는다.
>
> **1번이 최우선이다.** 카메라 자세 부호가 틀리면 라벨·BEV·거리·방위가 전부 무의미하다.

준비:

```bash
cd ~/2026-AMET && git pull
source /opt/ros/jazzy/setup.bash && source install/setup.bash
mkdir -p data/sessions            # 실차 bag 을 여기 남긴다
```

---

## 0. 먼저 한 바퀴 녹화한다

이후 항목 대부분이 이 bag 을 입력으로 쓴다. **점검보다 녹화가 먼저다** —
차량 시간이 가장 비싼 자원이다.

```bash
ros2 run amet_perception camera_pose_hold --ros-args --params-file config/vehicle/system.yaml &
./tools/perception/data_collection/record_session.sh   # TAG=vehicle_day1
```

콘 배치와 신호등이 보이는 상태로 **천천히 한 바퀴**. 출발선에서 **30 초 정지**(신호등 색 확인용).

---

## 1. 카메라 틸트 부호 ★최우선

시뮬은 `joint = +1 × command`(토픽 음수 = 아래)였다. **실차는 URDF 축(`0 1 0`)과 시뮬
SDF 축(`0 -1 0`)이 반대라 뒤집힐 수 있다.**

```bash
ros2 topic pub --once /camera/tilt std_msgs/Float64 "{data: -0.262}"
sleep 2 && ros2 topic echo /joint_states --once | grep -A3 camera_tilt_joint
```

| 판정 | |
|---|---|
| ✅ | `camera_tilt_joint` 가 **−0.26 근처** → 시뮬과 같다. `tilt_joint_sign: 1.0` 유지 |
| ❌ | **+0.26 근처** → 부호 반대. `tilt_joint_sign: -1.0` |
| ❌ | 0 근처에서 안 움직임 → 서보 미동작. 하드웨어 확인 |

**적용:** `config/vehicle/system.yaml` 의 `camera_pose_hold.tilt_joint_sign`
(지금 `0.0` = 자동 판별로 되어 있다 — 실측값으로 **고정**한다).

> 라벨 생성·BEV·검출기 거리가 모두 이 값을 통해 나온다. 여기서 틀리면 나머지 점검이 전부
> 헛수고다.

---

## 2. 카메라 내참

문서값은 `fx=261.559, cx=231.820, cy=169.603` 이다. **`/camera/camera_info` 는 신뢰할 수 없다**
(시뮬·실차 모두 값이 맞지 않는 것으로 확인됨).

가장 빠른 검증: **알려진 거리에 콘을 놓고 박스 높이를 본다.**

```text
콘 높이 0.38 m,  거리 d 에서 박스 높이 h ≈ fx × 0.38 / d
    fx=261.6 기준:  1 m → 99 px,  2 m → 50 px,  3 m → 33 px
```

| 판정 | |
|---|---|
| ✅ | 실측 h 가 예측의 ±10% 안 |
| ❌ | 벗어나면 `fx_실측 = h × d / 0.38` 로 다시 계산 |

**적용:** `config/vehicle/detector.yaml` 의 `fx`, `fy`, `cx`, `cy`.
`opencv/bev.py` 의 `FX/FY/CX/CY` 도 같은 값이어야 한다 — **두 곳이다.**

---

## 3. 렌즈 왜곡

시뮬은 `k1=-0.045` 였다. 실차는 광각이라 **더 클 것**이다.

도로 가장자리(직선)를 화면 **가운데**와 **좌우 끝**에 걸쳐 담고, 끝에서 휘는지 본다.

| 판정 | |
|---|---|
| ✅ | 눈에 띄게 휘지 않음 → 당장은 넘어간다 |
| ❌ | 휘면 → 검출 박스가 화면 가장자리에서 어긋난다. **콘 방위 오차로 직결** |

**조치:** 당장 고칠 수 없다. 대신 **콘 판단을 화면 중앙 위주로** 쓰도록 판제와 협의하고,
시간이 남으면 체커보드로 캘리브레이션한다.

---

## 4. 검출기 지연 ★두 번째로 중요

**다른 노드를 전부 띄운 상태에서** 잰다. 한가한 Pi 값은 대회를 대표하지 않는다.

```bash
ros2 launch amet_bringup detector.launch.py profile:=vehicle \
  model_path:=$PWD/models/object_detection/v12_refined/best_ncnn_model
ros2 topic echo /amet_detector/latency
```

시작 로그에서 **자동 감지된 스레드 수**를 먼저 본다:

```text
[INFO] NCNN 스레드 자동 = 4  (근거 {'os_cpu_count': 4, 'affinity': 4, 'cgroup_limit': None, ...})
```

| `processed_fps` | 조치 |
|---|---|
| **≥ 14** | ✅ 통과. 다음으로 |
| 10~14 | `ncnn_threads` 를 3 → 2 로 낮춰 재측정. 다른 노드와 코어를 나눠 쓰는 상황이다 |
| < 10 | 위를 해도 안 되면 **imgsz 256 export** 로 교체 (`data/exports/detect-cones_v10_256_ncnn_model`, 정확도 손실 −0.002) |
| < 7 | 검출기를 **출발선 전용**으로 돌리는 것 검토 — 신호등은 정지 상태라 지연이 무관하다 |

**`dropped_in_callback` 은 보지 않는다** — `sensor_data` QoS 라 미들웨어가 조용히 버려서
0 으로 나온다(시뮬에서 627 중 65 개만 처리하고도 0 이었다). **`processed_fps` 만 믿는다.**

**적용:** `config/vehicle/detector.yaml` 의 `ncnn_threads`.

> `OMP_WAIT_POLICY=passive` 는 launch 가 설정한다. `ros2 run` 으로 직접 띄우면 빠지고
> 노드가 경고한다 — 그 경고가 보이면 launch 를 쓴다. 스레드가 코어보다 많을 때
> **320 ms vs 33 ms** 의 차이다.

---

## 5. 콘 방위 부호

**틀리면 차가 반대로 조향한다.** 모델 성능과 무관한 좌표 규약 문제다.

콘을 **차 왼쪽**에 두고:

```bash
ros2 topic echo /amet/perception/state --once | grep cone_bearing_rad
```

| 판정 | |
|---|---|
| ✅ | **양수** |
| ❌ | 음수면 `detector_node._bearing_rad()` 의 부호. 판제와 함께 확인 |

---

## 6. 콘 검출 자체

시뮬 라벨로 학습한 모델이 실차 콘을 잡는가.

```bash
ros2 run rqt_image_view rqt_image_view /amet_detector/debug/compressed
```

박스마다 `클래스 conf 크기px 거리m` 이 찍힌다. **굵은 실선 = 판단에 씀, 어두운 가는 선 = 검출은
됐지만 안 씀.**

| 거리 | 시뮬 recall | 실차 판정 |
|---|---:|---|
| 1.7 m 이내 | 1.000 | ✅ 여기가 안 되면 심각하다 |
| 2.8 m | 0.972 | |
| 5.5 m | 0.919 | 떨어져도 치명적이지 않다 |

**실패 시:** ① `conf` 를 0.30 → 0.20 으로 (recall 이 평평한 구간이다) ② 그래도 안 되면
**실차 프레임으로 재학습** — 0 번에서 녹화한 bag 을 로컬로 가져간다.

---

## 7. 신호등 색 판정

출발선에 정지한 상태에서:

```bash
ros2 topic echo /amet_detector/traffic_diag
```

```json
{"visible":true,"box_h_px":41.2,"est_range_m":0.69,"led_pixels":268,
 "ratios":{"RED":0.0,"GREEN":0.97,"YELLOW":0.02},"reason":"ok",
 "state":"GREEN","confirmed":true,"green_flag":true}
```

`reason` 이 무엇을 고쳐야 하는지 말해 준다:

| `reason` | 뜻 | 조치 |
|---|---|---|
| `ok` | ✅ | — |
| `no_lit_pixels` | 램프가 임계를 못 넘음 | `lamp_min_saturation`·`lamp_min_value` 를 150 → 100 → 70 으로 낮춘다 |
| `colors_ambiguous` | 배경이 섞임 | 임계를 **올린다**. 시뮬에서 잔디가 이겨 판정의 절반이 YELLOW 였다 |
| `box_below_color_gate` | 박스가 25 px 미만 | 차를 더 앞으로. 그게 안 되면 `traffic_color_min_px` 를 낮추되 **정답률이 급락한다**(15~25 px 에서 35.8%) |
| `no_light_detected` | 검출 자체가 없음 | 6 번과 같은 문제. 신호등이 화면 안에 있는지부터 |

**적용:** `config/vehicle/detector.yaml` 의 `lamp_min_saturation`, `lamp_min_value`.

**최종 확인:** 빨강 → 초록으로 바뀔 때 `/traffic_light/green_flag` 가 **한 번** `true` 로 가고
유지되는가. 빨강일 때 `true` 가 뜨면 **즉시 중단** — 잘못된 GO 는 10 초 패널티다.

---

## 8. CV 도로 임계

`bev.py` 의 도로 마스크는 **BGR inRange** 라 AWB·조도에 가장 취약하다.

```bash
python3 tools/perception/opencv/tune_bev_thresholds.py preview \
    --bag data/sessions/<0번에서 녹화한 세션>/bag --out /tmp/bev.jpg
python3 tools/perception/opencv/tune_bev_thresholds.py sweep --bag ... --target road
```

| 판정 | |
|---|---|
| ✅ | `seed 도달` 90% 이상이고, 그 구간이 **넓다**(값을 ±20 바꿔도 유지) |
| ⚠️ | 구간이 좁다(±10 이내) → 실차에서 언제든 무너진다. 조명이 바뀌면 재점검 |
| ❌ | 어떤 값에서도 90% 가 안 나옴 → BGR 로는 안 된다. 판제와 대안 협의 |

**적용:** `opencv/bev.py` 의 `ROAD_R/G/B_LOW/HIGH`, `YELLOW_LOW/HIGH`.
자세한 배경은 [perception-s2-runbook.md](./perception-s2-runbook.md) §9.

---

## 9. 마지막 — 값을 기록한다

바꾼 값을 전부 커밋한다. **다음 날 아침에 왜 그 값인지 기억나지 않는다.**

```bash
git add config/vehicle/ src/amet_perception/amet_perception/opencv/bev.py
git commit -m "vehicle: 08-25 실측값 반영 (틸트 부호 X, fx Y, 램프 임계 Z)"
git push
```

측정한 숫자는 이 문서 아래 표에 남긴다.

### 실측 기록 (채워 넣는다)

| 항목 | 시뮬 값 | **실차 실측** | 날짜 |
|---|---|---|---|
| `tilt_joint_sign` | +1.0 | | |
| `fx` | 201.39 | 261.559 (문서값) | |
| `cx` | 240.0 | 231.820 (문서값) | |
| 렌즈 왜곡 육안 | k1 −0.045 | | |
| `ncnn_threads` 자동 감지 | — | | |
| `processed_fps` | — | | |
| `lamp_min_saturation` | 150 | | |
| `ROAD_G_HIGH` 평평 구간 | 70~130 | | |
