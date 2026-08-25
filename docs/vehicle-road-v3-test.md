# 실차 road v3 시험 — 연산량과 성능 (2026-08-25)

검출 모델은 **쓰지 않는다.** 콘 회피는 LiDAR 가 맡고, 신호등은 출발 위치와 등 위치가
고정이라 **고정 ROI** 로 본다. 카메라 연산은 road 하나에 몰아준다.

브랜치는 `race` 다. 모델은 `models/road_segmentation/v3_binary/best_ncnn_model` 에
들어 있으므로 `git pull` 만 하면 된다.

---

## 0. 먼저 한 바퀴 녹화한다

이후 항목 대부분이 이 bag 을 입력으로 쓴다. **차량 시간이 가장 비싼 자원이다.**

```bash
cd ~/2026-AMET && git checkout race && git pull
colcon build --symlink-install && source install/setup.bash
./tools/perception/vehicle_logging/record_vehicle_session.sh
```

---

## 1. 연산량 — 스레드 수를 쓸어본다 ★먼저

```bash
./tools/perception/vehicle_logging/road_sem_thread_sweep.sh
# THREADS="1 2 3 4" SECONDS_PER_RUN=40 로 조절
```

**NCNN 스레드가 가용 코어보다 많으면 스핀 대기로 10 배 넘게 느려진다.** 코드스페이스에서
320 ms 였던 것이 스레드 1 에서 21 ms 였다(s2-runbook §6.6). Pi 는 코어가 적고 다른
노드와 나눠 쓰므로 **한가한 상태의 값은 의미가 없다** — 주행 stack 을 전부 띄운 채 잰다.

| 보는 값 | 뜻 |
|---|---|
| `total_ms_median` | 15 fps 예산은 66.7 ms |
| `processed_fps` | 10 미만이면 노드가 스스로 경고한다 |
| `keep_ratio` | 1.0 이 아니면 프레임을 흘리고 있다 |
| `inter_publish_p95_ms` / `max_gap_ms` | **제어가 느끼는 것은 간격이다.** 중앙값이 좋아도 간격이 튀면 조향이 끊긴다 |

고른 값은 `config/vehicle/road_sem.yaml` 의 `ncnn_threads` 에 적는다.

---

## 2. 성능 — 정답이 없으므로 자기 진단으로 잰다

```bash
ros2 run amet_perception road_sem_node --ros-args \
    --params-file config/vehicle/road_sem.yaml \
    -p model_path:=$PWD/models/road_segmentation/v3_binary/best_ncnn_model \
    -p publish_debug_image:=true &

ros2 bag record -o /tmp/road_run \
    /amet_road_sem/diagnostics /amet_road_sem/latency \
    /amet/perception/planning_lane_sem </dev/null
# 한 바퀴 주행 후 Ctrl-C

python3 tools/perception/vehicle_logging/score_road_sem_run.py /tmp/road_run
```

판정 항목과 근거:

| 항목 | 기준 | 왜 |
|---|---|---|
| lane 유효 비율 | ≥ 0.90 | |
| **유효/무효 전환 (분당)** | ≤ 12 | 비율이 높아도 **자주 흔들리면** 제어가 못 따라간다 |
| 처리 fps | ≥ 10 | |
| **CV fallback 비율** | ≤ 0.20 | 높으면 **학습 모델이 실차에서 안 먹는 것**이다 |
| 발행 간격 p95 | ≤ 100 ms | |
| **최대 공백** | ≤ 200 ms | 15 fps 기준 세 프레임을 통째로 건너뛴 것 |

> ⚠️ **정답 대조가 아니라 자기 진단이다.** 마스크가 통째로 엉뚱한 곳에 있어도 진단은
> 건강해 보일 수 있다. `~/debug/compressed` 를 **눈으로 한 번 보는 절차를 이 게이트
> 위에 둔다** — 코너, 콘 옆, 흰선 바깥 잔디로 번지는지.

```bash
ros2 run rqt_image_view rqt_image_view /amet_road_sem/debug/compressed
```

---

## 3. 출발 신호 — 검출기를 빼면 여기가 빈다 ★

`green_flag` 를 내던 것은 검출기였다. 검출기를 안 띄우면 **판제가 출발 신호를 영영
못 받는다.** 고정 ROI 노드로 대신한다.

```bash
ros2 run amet_perception traffic_light_node --ros-args -p roi_x_start:=300
```

`roi_x_start` 는 화면에서 그 x 오른쪽만 본다(기본 300, 폭 480 기준). **출발 위치에
차를 세우고 그 창 안에 등이 들어오는지 먼저 확인한다.**

```bash
ros2 topic echo /traffic_light/green_flag
```

| 확인 | |
|---|---|
| 빨강일 때 `true` 가 뜨는가 | **즉시 중단.** 잘못된 GO 는 10 초 패널티 |
| 초록으로 바뀔 때 한 번 `true` 로 가고 유지되는가 | |
| **주행 사이에 노드를 재시작하는가** | 래치가 `TRANSIENT_LOCAL` 이라 지난 주행의 `true` 가 새 구독자에게 그대로 간다 (interfaces.md) |

---

## 4. 기록

바꾼 값을 커밋한다. **다음 날 아침에 왜 그 값인지 기억나지 않는다.**

| 항목 | 기본값 | **실측** | 날짜 |
|---|---|---|---|
| `ncnn_threads` | 2 | **1** (4코어 보드, 2 이상은 급격히 느려짐 — 아래 참고) | 2026-08-25 |
| `total_ms_median` | — | **40~46 ms** (threads=1, 예산 66.7ms 안) | 2026-08-25 |
| `max_gap_ms` | — | **94~98 ms** (threads=1) | 2026-08-25 |
| `fallback_rate` | — | **~1.0** (실내 측정 — 아래 ⚠ 참고, 트랙 재측정 필요) | 2026-08-25 |
| `roi_x_start` | 300 | | |
| 카메라 틸트 | 15° | 15° (camera_pose_hold 자동 정합) | 2026-08-25 |

**스레드 스윕 전체 결과** (`road_sem_thread_sweep.sh`, 4코어 보드, 회당 40초 2회):

| threads | total_ms_median | processed_fps | keep_ratio | max_gap_ms |
|---:|---:|---:|---:|---:|
| **1** | **40~46** | **15.0** | 1.0 | 94~98 |
| 2 | 52~114 | 8.7~11.5 | 1.0 | 205~232 |
| 3 | 124~153 | 5.9~7.4 | 1.0 | 275~367 |
| 4 | 140~158 | 5.6~6.4 | 1.0 | 411~473 |

`threads=1`만 예산 안에 들고 나머지는 스레드 수에 비례해 급격히 나빠진다 —
s2-runbook §6.6의 스핀 대기 경고가 이 보드에서도 그대로 재현됐다. **`ncnn_threads: 1`로
`config/vehicle/road_sem.yaml`에 반영함.**

> ⚠️ **`fallback_rate ≈ 1.0`은 이번 측정이 트랙이 아니라 실내에서 이뤄졌기 때문이다.**
> `/amet_road_sem/diagnostics`의 `semantic_gate`를 직접 찍어 보면 `implausible_width`
> (추정 폭이 0.4~1.1m 밖) / `insufficient_near_rows`(근거리 유효 행 부족)로 떨어진다 —
> 코드 결함이 아니라 눈앞에 도로가 없어서 나는, 예상된 결과다. **모델이 실제로 쓸
> 만한지는 이 값으로 판단할 수 없다.** 2번 항목(성능 자기진단)은 반드시 실제 대회
> 트랙 위에서 한 바퀴 녹화해 다시 재라 — 연산량(1번)은 이미 통과했다.

---

## 안 하는 것과 그 이유

| | |
|---|---|
| 검출 모델(v15) | 안 띄운다. 카메라 연산을 road 에 몰아준다. 콘은 LiDAR |
| `/amet_detector/*` 토픽 | 따라서 나오지 않는다. 판제는 원래 구독하지 않는다 |
| `planning_lane_sem` → `planning_lane` 전환 | **아직 안 한다.** road_sem 은 shadow 토픽으로 낸다. 1·2 를 통과한 뒤에 판제와 합의해서 바꾼다 |
