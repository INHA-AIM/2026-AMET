# S2 수집 파이프라인 실증 runbook

> 대회 당시 기록입니다. 현재 실행 명령과 실차 설정은 [main 안내](../README.md)를 따르세요.
> 시뮬 서비스는 종료됐고 구형 실행 명령과 주행 허용 조건은 현재와 다릅니다.

> **대상:** 시뮬레이터(Codespaces)에서 이 파이프라인을 처음 돌려보는 사람 또는 Claude.
> **목적:** S3(자동 라벨 생성)로 넘어가기 전에, 수집된 bag 이 라벨을 만들 수 있는 상태인지 확인.
>
> 구현 배경은 [perception-primer.md](./perception-primer.md), 절차는
> [perception-workflow.md](./perception-workflow.md#수집-세션-s2) 를 본다.

## 왜 runbook 이 필요한가

이 파이프라인에는 **개발 환경에서 검증할 수 없었던 가정**이 몇 개 있다. ROS 2 와 시뮬레이터가
없는 곳에서 만들었기 때문이다. 단위 테스트로 커버한 부분은 커버했지만, 실제 출력 형식과
성능은 시뮬에서만 확인된다.

**§4 의 미검증 가정을 먼저 읽고, 각 항목의 확인 명령을 실행해 결과를 기록해 주세요.**
가정이 깨지면 그 자리에서 고쳐야 S3 가 사상누각이 되지 않는다.

## 0. 자동 점검 (먼저 이걸 돌리세요)

§2 의 노드 둘을 띄운 뒤 아래 한 줄이면 U1~U4 를 전부 점검한다. 읽기만 하고 아무것도 바꾸지 않는다.

```bash
./tools/perception/data_collection/verify_s2.sh
```

출력에 `[실패]` 가 있으면 §4 에서 해당 항목을 찾아 조치한다. **출력 전체를 그대로 공유**하면
`ros2 topic echo` 의 실제 형식과 실측 Hz 가 같이 담기므로 §5 를 따로 채우지 않아도 된다.

아래 §1~§3 은 수동으로 하나씩 확인하고 싶을 때 본다.

## 1. 사전 조건

```bash
cd ~/physicar_ws/2026-AMET
git pull --rebase
colcon build --symlink-install && source install/setup.bash
```

시뮬레이터가 **대회 월드**로 떠 있어야 한다.

```bash
curl -s http://localhost/sim/api/world | python3 -m json.tool | head -6
```

`"world_id": "71e69ee938032295503bfed557fde18c"`, `"display": "AMET 2026"` 이어야 한다.
`e09090b0...` 이면 연습 월드다 — 트랙 길이·도로폭·콘 크기가 달라 라벨이 무의미해진다.

## 2. 실행

터미널 셋을 쓴다.

```bash
# 터미널 1 — 카메라 각도 고정
ros2 run amet_perception camera_pose_hold --ros-args --params-file config/system.yaml

# 터미널 2 — 시뮬 정답 재발행
ros2 run amet_perception sim_truth_publisher --ros-args --params-file config/system.yaml

# 터미널 3 — 녹화 (30초면 충분하다)
SCENARIO="실증 테스트, 정지 상태" ./tools/perception/data_collection/record_session.sh
```

## 3. 통과 기준

### 3.1 카메라 각도 (터미널 1)

```
카메라 자세 정합 — tilt: 관측 -14.83deg 목표 -15.00deg, pan: ... 수집·추론 가능.
```

`정합` 이 안 뜨면 녹화가 거부된다. 각도가 틀어진 채 모은 데이터는 라벨이 전부 어긋나므로
이건 의도된 동작이다.

### 3.2 정답 재발행 (터미널 2)

```
시뮬 정답 재발행 시작: http://localhost/sim/api (use_sim_time=True). ...
월드: AMET 2026 (world_id 71e69ee9..., evaluation True)
물체 구성: light 1, object 6, wall 4
폴링률 — vehicle 19.4/20Hz (지연 12ms, 실패 0) | objects 5.0/5Hz (지연 9ms, 실패 0)
```

- `물체 구성` 이 **light 1, object 6, wall 4** 여야 한다
- `폴링률` 에 `목표 미달` 표시가 없어야 한다

### 3.3 녹화 (터미널 3)

```
SESSION : <레포>/data/sessions/20260821_123251_brightness_0.2
world   : {'world_id': '71e69ee9...', ...}
tilt    : 15.0 deg 아래
topics  : 12개
```

`world` 가 비어 있거나 `{'raw': ...}` 면 **§4 U1 이 깨진 것**이다 — 그 출력을 그대로 보고해 주세요.

### 3.4 결과 검사

Ctrl+C 로 녹화를 끝낸 뒤:

```bash
SESSION=$(ls -td data/sessions/*/ | head -1)   # 저장 위치 규칙: data/README.md
cat "$SESSION/meta.json"
ros2 bag info "$SESSION/bag"
```

**녹화가 끝나면 라벨을 만들고 반드시 오버레이를 먼저 본다** (S4). mAP 는 train/val 이 같이
틀리면 정상으로 보여 육안 검증을 대체하지 못한다 — 2026-08-21 에 신호등 라벨이 밀린 채 학습이
끝난 뒤 발견했다.

```bash
python3 tools/perception/dataset/generate_labels.py "$SESSION"
python3 tools/perception/dataset/overlay_labels.py "$SESSION/dataset" --limit 20
git add data/manifest.yaml && git commit -m "data: 수집본 등록" && git push
```

`meta.json` 확인:

- [ ] `world.world_id` 가 `71e69ee938032295503bfed557fde18c`
- [ ] `camera_tilt_down_deg` 가 숫자 (문자열이나 null 이 아님)

`bag info` 확인 — 아래 넷이 **모두 0 이 아닌 개수**여야 한다. 하나라도 0 이면 라벨을 만들 수 없다.

- [ ] `/camera/image_raw/compressed`
- [ ] `/joint_states`
- [ ] `/sim_truth_publisher/vehicle_pose`
- [ ] `/sim_truth_publisher/objects`

### 3.5 시간 정합 (가장 중요)

카메라 프레임과 pose 가 **같은 시계**로 stamp 돼야 짝지을 수 있다.

```bash
python3 tools/perception/data_collection/check_bag.py "$SESSION/bag"
```

## 4. 미검증 가정

개발 환경에 ROS 2 와 시뮬레이터가 없어 확인하지 못한 것들이다. **각 항목을 확인하고 결과를
기록해 주세요.**

### U1 — `ros2 topic echo --field data` 의 출력 형식

`record_session.sh` 가 `world` 와 `locked` 를 이 명령으로 읽는다. 출력 형식이 배포판마다
달라서 [`session_meta.py`](../tools/perception/data_collection/session_meta.py) 에서
값만 / `data:` 접두 / `---` 구분자 / 따옴표 이스케이프 네 변형을 모두 받도록 했고
단위 테스트 17개로 커버했다. **하지만 Jazzy 의 실제 출력은 보지 못했다.**

```bash
echo "--- world ---"
ros2 topic echo /sim_truth_publisher/world std_msgs/msg/String --once --field data | cat -A | head -5
echo "--- locked ---"
ros2 topic echo /camera_pose_hold/locked std_msgs/msg/Bool --once --field data | cat -A | head -5
```

`cat -A` 로 보이지 않는 문자까지 확인한다. **이 출력을 그대로 기록해 주세요.**
`meta.json` 의 `world` 가 정상이면 통과다.

### U2 — 20 Hz HTTP 폴링이 유지되는가

`/sim/api/pose` 를 20 Hz 로 부르는데, 4 vCPU 클라우드 머신에서 유지될지 모른다.
못 따라가면 프레임과 pose 사이 시간 간격이 벌어져 라벨 위치가 밀린다.

터미널 2 의 `폴링률` 로그를 10 초 이상 관찰한다.

| 관찰 | 조치 |
|---|---|
| `vehicle 19~20/20Hz` | 통과 |
| `목표 미달` 이 계속 뜸 | `vehicle_rate_hz` 를 10 으로 낮추고 재측정 |
| `지연` 이 50ms 초과 | `request_timeout_sec` 를 늘리고, rate 를 낮춤 |
| `실패` 가 계속 증가 | API 주소·시뮬 상태 확인 |

**관찰된 실측 Hz 와 지연을 기록해 주세요.** S3 의 보간 방식이 여기에 달려 있다.

### U3 — 카메라와 pose 의 시계가 같은가

카메라 프레임은 gz 브리지가 **시뮬 시간**으로 stamp 한다. `sim_truth_publisher` 는
`use_sim_time: true` 로 맞춰 뒀지만 실제로 정렬되는지는 확인해야 한다.

`check_bag.py` 의 `시계 정합` 항목이 이걸 본다. 두 토픽의 stamp 범위가 겹치지 않으면
**서로 다른 시계**를 쓰는 것이고, 그러면 S3 를 시작할 수 없다.

**실측 (2026-08-21, 대회 월드, 정지 상태) — 정합됐다.** 같은 시뮬 시계를 쓴다.

| 항목 | 값 |
|---|---|
| 시작 시각 차이 | -0.060 s |
| 범위 겹침 | 예 |
| 매칭 간격 median / p95 / max | 10~15 / 25 / 60~160 ms (2회 측정) |
| 12초 창에서 카메라 / pose 개수 | 164~173 / 228~231 |

p95 25 ms 는 1 m/s 에서 약 25 mm 오차다. 도로 반폭 0.4125 m 에 비하면 무시할 수 있어
S3 는 **가장 가까운 pose 를 그냥 집어도** 된다(보간 없이 시작해도 무방).

`verify_s2.sh` 의 `임시 bag 생성 실패` 는 **시계 문제가 아니라 점검 스크립트 자체의 버그**
였다(2026-08-21, 원인 확정 후 수정됨). 남겨 두는 이유는 같은 함정을 또 밟기 쉽기 때문이다.

`ros2 bag record` 는 **stdin 이 터미널이면** 키보드 제어(SPACE 일시정지)를 켜려고 터미널
설정을 건드린다. 그런데 `timeout` 은 (`--foreground` 없이 쓰면) 자식을 **별도 프로세스
그룹**에 둔다. 백그라운드 프로세스 그룹에서 터미널을 만지는 순간 레코더가 그대로 멈춰
로그 한 줄(0 바이트 `~/.ros/log/python3_*.log`)도 남기지 않고 12 초를 보내고, bag 디렉터리도
만들어지지 않는다. `Press SPACE for pausing/resuming` 로그가 **없으면** 이 경우다.

- 조건: `timeout` + 대화형 터미널(stdin=tty) + 출력 리다이렉트. 셋이 겹쳐야 재현된다.
- 조치: `</dev/null` 로 stdin 을 끊는다(키보드 제어 자체가 필요 없다). `timeout --foreground`
  도 같은 효과.
- **`record_session.sh` 는 영향 없다** — `timeout` 없이 `exec` 로 띄우므로 포그라운드다.
  실제 수집은 처음부터 정상이었다.

메시지를 하나도 못 받았을 때도 같은 `임시 bag 생성 실패` 가 난다(ros2bag 이 빈 디렉터리를
스스로 지운다). 그래서 스크립트가 한 번 재시도하고 `ros2 bag record` 원문을 출력한다 —
그래도 실패하면 그 원문을 그대로 공유한다.

### U4 — `/clock` 이 실제로 발행되는가

`use_sim_time: true` 인데 `/clock` 이 안 오면 노드가 pose 발행을 보류하고 경고를 낸다
(0 으로 stamp 된 데이터가 쌓이는 것보다 낫다).

```bash
ros2 topic hz /clock
```

터미널 2 에 `시계가 아직 0 이다` 경고가 계속 뜨면 `use_sim_time: false` 로 바꿔 재시도하고,
그 경우 U3 를 반드시 다시 확인한다.

## 5. 결과 보고

아래를 채워서 공유해 주세요. S3 설계가 이 값들에 직접 의존합니다.

```text
U1  world echo 출력:      (cat -A 결과 그대로)
    locked echo 출력:     (cat -A 결과 그대로)
    meta.json world:      정상 / 깨짐
U2  vehicle 실측:         __._ Hz, 지연 __ ms, 실패 __
    objects 실측:         __._ Hz
U3  시계 정합:            통과 / 실패
U4  /clock:               __._ Hz / 없음
bag 토픽별 메시지 수:      (ros2 bag info 결과)
막힌 지점:                 (있으면 로그 그대로)
```

### 실증 결과 — 2026-08-21 (시뮬, 대회 월드, 정지 상태)

```text
U1  world echo 출력:      {"world": "custom_71e69...", "world_id": "71e69ee938032295503bfed557fde18c",
                           "rev": "msxw4l0xae4bc354", "display": "AMET 2026", "evaluation": true}$
                          → 한 줄, 'data:' 접두 없음, 따옴표 이스케이프 없음
    locked echo 출력:     True$   ← 파이썬식 대문자 True. grep -qiw 'true' 로 받는다
    meta.json world:      정상 (session_meta.py 가 그대로 파싱)
U2  vehicle 실측:         19.9 Hz, 지연 1~5 ms, 실패 0
    objects 실측:         5.0 Hz
U3  시계 정합:            통과 (위 표)
U4  /clock:               189.6 Hz
```

U1~U4 전부 통과. **S3(자동 라벨 생성)로 넘어갈 수 있다.**
실차(08-25)에서는 U1·U2 가 달라질 수 있으니 이 표를 다시 채운다.

## 6. 시뮬에서 검출기 돌려보기 (2026-08-23)

학습한 모델이 실제로 동작하는지, 부하가 얼마인지 시뮬에서 먼저 본다.

```bash
git pull
source /opt/ros/jazzy/setup.bash && source install/setup.bash

ros2 launch amet_bringup detector.launch.py profile:=sim \
  model_path:=$PWD/models/object_detection/v15_refined/best_ncnn_model
```

**모델은 Git 에 들어 있다.** `git pull` 만 하면 된다 — 따로 파일을 옮길 필요 없다
(`models/README.md` 규칙: 배포하는 소형 산출물은 커밋한다).

> `profile:=sim` 이 중요하다. 시뮬 내참(`fx=201.39, cx=240`)과 실차(`fx=261.559,
> cx=231.82`)가 달라서, 틀리면 방위와 거리가 통째로 어긋난다.

### 6.1 무엇을 보나

| 토픽 | 내용 |
|---|---|
| `/amet/perception/state` | 판제 계약. 콘 방위·거리·신뢰도, 신호등 색 |
| `/amet_detector/latency` | 전처리/추론/후처리 시간 (5 초마다 JSON) |
| `/amet_detector/debug/compressed` | 박스를 그린 이미지 |

```bash
# 동작 확인 — 콘 앞에 세워두고
ros2 topic echo /amet/perception/state

# 부하 확인 (제일 중요)
ros2 topic echo /amet_detector/latency
# {"n":75,"dropped":0,"decode_ms":1.2,"infer_ms":18.4,"post_ms":0.6,
#  "total_ms_median":20.2,"total_ms_p95":24.1,"budget_ms":66.7}

# 눈으로 확인
ros2 run rqt_image_view rqt_image_view /amet_detector/debug/compressed
```

노드 로그에도 5 초마다 요약이 뜨고, 중앙값이 **66.7 ms**(프레임 예산)를 넘으면
경고로 바뀐다.

### 6.2 확인할 것

- [ ] `cone_detected` 가 콘이 보일 때만 true 인가 (유령 검출 없나)
- [ ] `cone_bearing_rad` 부호가 맞나 — **콘이 왼쪽에 있으면 양수**
- [ ] `cone_range_m` 이 눈대중과 맞나 (박스 높이 기반이라 LiDAR 보다 부정확하다)
- [ ] 출발선에서 `traffic_state` 가 3(GREEN)/1(RED)로 바뀌나
- [ ] `dropped` 가 0 인가 — 0 이 아니면 추론이 프레임 주기를 못 따라가는 것이다
- [ ] `total_ms_median` 이 66.7 ms 대비 얼마인가

시뮬 PC 는 차량보다 훨씬 빠르므로 **여기서의 지연은 하한선**이다. 실차 수치는
08-25 에 같은 방법으로 잰다(학습 runbook §20.3).

### 6.3 실측 결과 (2026-08-23, Codespaces)

bag 을 격리 도메인(`ROS_DOMAIN_ID=42`)에서 재생하고 같은 bag 의 정답과 대조했다. 라이브
시뮬을 건드리지 않고, 프레임마다 정답 pose·물체로 방위·거리를 계산해 비교할 수 있다.

```bash
ROS_DOMAIN_ID=42 ros2 launch amet_bringup detector.launch.py profile:=sim \
  model_path:=$PWD/models/object_detection/v15_refined/best_ncnn_model
ROS_DOMAIN_ID=42 ros2 bag record -o /tmp/det /amet/perception/state /amet_detector/latency </dev/null &
ROS_DOMAIN_ID=42 ros2 bag play data/sessions/<세션>/bag --clock </dev/null
```

**정확성 — 문제 없다.**

| 항목 | 결과 |
|---|---|
| 방위 부호 | **100% 일치** (콘 왼쪽 = 양수) |
| 방위 오차 | mean +0.10°, median \|오차\| **0.27°** |
| 콘 검출 (12 px 이상 정답 기준) | TP 45 · **FP 0** · FN 2 · TN 20 |
| 신호등 (start_line_light, red→green) | **57/59 (96%)** · RED 17/17 · GREEN 40/42 · confidence median 0.97 |

**거리는 체계적으로 짧게 나온다.** 박스 높이 방식은 실제의 0.62~0.84 배다. 원인은 모델이
아니라 공식이다 — 검출 박스는 투영 박스와 거의 같은데(1.21 vs 1.20 m), 3D 박스의 앞아래
꼭짓점이 근거리에서 크게 아래로 투영돼 박스가 실제보다 높아진다. **박스 아랫변 + 지면 가정**
(카메라 높이 0.1384 m, tilt 15°)으로 바꾸면 3.5 배 정확하다.

| 실제 거리 | 박스 높이 방식 | 지면 가정 방식 |
|---|---|---|
| 0~1.5 m | −0.35 m (0.62x) | −0.13 m (0.84x) |
| 1.5~2.5 m | −0.64 m (0.70x) | −0.15 m (0.92x) |
| 2.5~3.5 m | −0.60 m (0.79x) | −0.04 m (0.99x) |
| 3.5~6.0 m | −0.75 m (0.84x) | +0.21 m (1.04x) |
| **median \|오차\|** | **0.84 m** | **0.24 m** |

**지연은 예산을 크게 넘는다 — 다만 이 머신 수치는 오염돼 있다.**

| 항목 | 값 | 비고 |
|---|---|---|
| ncnn 추론 (median) | ~~347 ms~~ → **45 ms** | ~~예산의 5.2 배~~ **설정 문제였다 — §6.6** |
| ultralytics 래퍼 오버헤드 | 0.3 ms | 문제 아님 |
| **첫 추론 (콜드스타트)** | **11.5 초** | 워밍업으로 해결(커밋 `1a45561`) |
| 처리율 | ~~10%~~ → **96%** | 위와 같은 원인 |
| 환경 | **aarch64 Neoverse-V1 4코어**, load 8~11 | 프로세스가 실제로 받는 것은 **약 1 코어** |

> **아래 지연 수치는 오해였다.** 원인은 CPU 도, ARM 도, ncnn 도, 모델도 아니고 **NCNN
> 스레드 수가 가용 코어보다 많았던 것**이다. 고친 뒤 같은 머신에서 45 ms(처리율 96%)가
> 나온다. 경위와 실측은 **§6.6**. 아래 문단은 원인을 찾기 전의 기록이다.

`OMP_NUM_THREADS` 1/2/4 가 차이 없다(352/352/342 ms) — 스레드 경쟁이 아니라 CPU 자체가
모자란다. 이 컨테이너가 **ARM 서버 코어**라 x86 데스크톱 수치(8.7 ms)보다는 Pi 쪽에 가깝지만,
시뮬이 코어를 다 쓰는 상태라 그대로 실차 예측에 쓸 수는 없다.

**`dropped` 지표는 신뢰할 수 없다.** 위 실측에서 90% 의 프레임이 처리되지 않았는데
`dropped` 은 **0** 이었다. `qos_profile_sensor_data`(best effort)라 콜백이 막혀 있는 동안
미들웨어가 조용히 버리고, `_dropped` 는 콜백에 도달한 것만 센다. §6.2 의 "dropped 가 0 인가"
항목은 이 상태로는 의미가 없다 — `n / 로그주기`(처리 fps)를 카메라 발행률과 비교해야 한다.

**`imgsz` 를 내려도 이득이 작다.** 스레드를 바로잡은 뒤 재보면 320 은 24.5 ms, 256 은
20.9 ms 다(픽셀 36% 감소에 15% 이득). export 가 320×320 고정이라 그래프의 reshape 와
어긋나는 크기는 위험하다 — **한 프로세스에서 imgsz 를 바꿔가며 호출하면 힙이 손상돼 죽는다**
(`corrupted size vs. prev_size`). 해상도로 속도를 얻으려면 그 크기로 **재 export** 한다.

### 6.4 권고

> ✅ **네 항목 모두 반영됐다 (2026-08-24, 커밋 `1a45561`).** 1·2·3 은 `detector_node` 에,
> 4 는 해상도별 export 로. 다만 스레드를 고친 뒤 imgsz 이득이 작아져(§6.6) 4 는
> 우선순위가 내려갔다.

1. **거리는 지면 가정으로 바꾸거나 LiDAR 를 쓴다.** `/lidar_obstacle_detector` 가 이미 돌고
   있으니, 검출기는 방위·클래스, 거리는 LiDAR 가 맡는 조합이 가장 정확하다
2. **시작할 때 더미 프레임으로 워밍업한다.** 11.5 초 공백은 도전 1회에서 치명적이다
3. **처리 fps 를 latency JSON 에 넣고 그걸로 판단한다.** `dropped` 은 0 으로 나온다
4. **속도는 재 export 로만 얻는다** — imgsz 축소나 int8 양자화(`quantize: null` 상태).
   Pi 실측(08-25) 전에 220/160 export 를 미리 만들어 두면 그 자리에서 비교할 수 있다

### 6.5 손주행 육안 확인과 그 원인 (2026-08-23)

시뮬을 혼자 쓰는 20분 동안 VNC(`/vnc/`)에 `rqt_image_view` 로
`/amet_detector/debug/compressed` 를 띄우고 웹 UI 로 손주행하며 봤다.

| 관찰 | 판정 |
|---|---|
| 콘: 인식이 필요한 거리 안에서는 **bbox 가 핏하다** | 정상 |
| 콘: **멀리 있는 것은 조금 어긋난다** | 알려진 한계 — 학습 필터가 6 m 밖을 잘랐고(§15.2), 시뮬 카메라 왜곡 `k1=-0.045` 가 화면 가장자리에서 커진다(§6.3) |
| 신호등: **조금 멀어지면 인식이 끊긴다** | **모델이 아니라 설정 문제** — 아래 ① |
| 신호등: 출발선에서 **bbox 가 하우징보다 조금 크다** | **모델이 아니라 라벨 기하 문제** — 아래 ② |

#### ① `min_box_px` 가 클래스 공통이라 신호등을 2.4 m 에서 잘라낸다

> ✅ **해결됨 (2026-08-24).** 클래스별로 나눴고, 지금은 **검출 보고 임계를 더 낮춰**
> (light 4 px) 인식 상한을 관찰할 수 있게 열어 뒀다. 신뢰 게이트는 따로다 — §7.

`detector_node` 는 `height < min_box_px` 를 클래스 구분 없이 버린다(`min_box_px: 12.0`).
핀홀 환산(`d = fx·H/h`, 시뮬 `fx=201.39`)으로 보면 같은 12 px 이 클래스마다 전혀 다른 거리다.

| 임계 | cone (0.38 m) | traffic_light (0.1415 m) |
|---|---|---|
| 6 px | 12.75 m | **4.75 m** |
| 8 px | 9.57 m | 3.56 m |
| **12 px** | **6.38 m** | **2.37 m** |
| 16 px | 4.78 m | 1.78 m |

즉 신호등은 **2.37 m 를 넘으면 검출돼도 버려진다.** 학습 데이터에는 5 m 까지 들어 있고
(`filter_labels` 의 신호등 거리 한계가 5 m), 검출기 정확도 검증에서도 근거리 판정은
96% 였다(§6.3) — 데이터도 모델도 아니고 임계값이 자른 것이다.

**권고:** `min_box_px` 를 클래스별로 준다. `filter_labels.py` 가 이미 클래스별 거리 한계로
학습셋을 만들었으니 그 값에 맞추면 된다 — **cone 12 px(6.4 m), traffic_light 6 px(4.75 m)**.

#### ② 라벨 박스가 하우징보다 두껍다 — 모델은 라벨을 충실히 재현한 것

> ✅ **해결됨 (2026-08-24).** 패널 기하로 재생성하고(학습 runbook §24) 보이는 픽셀로
> 정제했다(§25). 폭 여유 42% → 2%, 가로 중심 어긋남 4.59 px → 0.00 px.

신호등 라벨은 **collision 박스**(0.0326 × 0.08 × 0.1415)로 만들지만, 눈에 보이는 패널은
훨씬 얇다 — SDF `visual`: body 0.008 × 0.08 × 0.1422(pitch −10°), 램프가 x 로 ~0.0126 까지
돌출. 모델 yaw 가 1.3788 rad 이라 정면에서 보면 **collision 의 두께가 폭으로 투영돼** 근거리에서
박스가 하우징보다 넓어진다. 출발선(0.3~1 m)이 가장 심한 조건이다.

**권고:** 수동 라벨링보다 **라벨 기하를 패널로 바꾸는 것이 먼저다.** 필요한 값이 이미
bag 에 기록된다 — `/sim_truth_publisher/traffic_lights` 의 `panel`:
`px 0.00751, pz 0.07206, pitch -0.1745, lamp_r 0.02784`. 이걸로 라벨을 재생성하면 시뮬
전 세션이 일관되게 좁아진다(사람 손이 안 들어가고 재현된다).

#### 수동 라벨링(Roboflow 등)은 언제 필요한가

시뮬은 정답 기하가 있으니 **수동 라벨링은 최후 수단**이다. ①②를 고치고 재학습해도 남는
문제라면 그때가 맞고, 그때도 대상은 시뮬이 아니라 **실차 프레임**이다 — 실차는 정답 기하가
없고 조도·색·왜곡이 달라서(§4의 sim2real 표) 손라벨의 값이 가장 크다.

#### 이번 테스트에서 쓴 방법 (재현용)

```bash
# 1) 정량 검증 — 격리 도메인에서 bag 재생 + 같은 bag 정답과 대조 (§6.3)
ROS_DOMAIN_ID=42 ros2 launch amet_bringup detector.launch.py profile:=sim \
  model_path:=$PWD/models/object_detection/v15_refined/best_ncnn_model
ROS_DOMAIN_ID=42 ros2 bag play data/sessions/<세션>/bag --clock </dev/null

# 2) 육안 확인 — VNC 화면(:1)에 뷰어를 띄우고 웹 UI 로 손주행
ros2 launch amet_bringup detector.launch.py profile:=sim debug_image:=true \
  model_path:=$PWD/models/object_detection/v15_refined/best_ncnn_model
DISPLAY=:1 ros2 run rqt_image_view rqt_image_view /amet_detector/debug/compressed
#   브라우저에서 <코드스페이스 주소>/vnc/ 로 접속
```

부하 주의 — 시뮬(gz+ruby)만으로 4 코어 중 2 코어 가까이 쓴다. 그래서 검출기가 실제로 받는
것은 **약 1 코어**이고, NCNN 스레드 수를 그에 맞춰야 한다(§6.6). 육안 확인만 할 때는 다른
노드를 켜 둔 채로 봐도 된다.
뷰어는 검출 주기(2~3 fps)로만 갱신되므로 **천천히 몰거나 세워두고** 보는 편이 정확하다.

### 6.6 지연의 진짜 원인 — NCNN 스레드 수 (2026-08-23~24)

§6.3 의 347~480 ms 는 **모델도, ARM CPU 도, ncnn 도, `.pt`/ncnn 선택도 원인이 아니었다.**
NCNN 은 로드 시점에 `opt.num_threads` 를 **머신의 코어 수**로 정하는데, 그 값이 프로세스가
**실제로 받는** 코어보다 많으면 스레드가 OpenMP 배리어에서 스핀(기본 `openmp_blocktime=20ms`)
하며 CPU 를 계산이 아니라 대기에 태운다.

같은 이미지·같은 모델·같은 머신(이 컨테이너, 4 코어를 시뮬과 공유해 실효 약 1 코어):

| NCNN 스레드 | OpenMP 대기 | 추론 median | 사용 코어 |
|---|---|---|---|
| 4 (기본) | active (기본) | **320~360 ms** | 1.01 |
| 2 | active | 77.3 ms | 0.92 |
| **1** | active | **21.4 ms** | 0.95 |
| 4 | **passive** | 33.5 ms | 0.91 |
| 1 | passive | 22.5 ms | 0.96 |

**15 배 차이**다. 두 가지 레버가 있고 성격이 다르다.

- **스레드 수를 가용 코어에 맞춘다** — 근본 해결. `ncnn_threads` 파라미터(커밋 `1a45561`)로
  로드 전에 정한다. 가용 코어를 알 때 가장 빠르다
- **`OMP_WAIT_POLICY=passive`** — 안전망. 스레드가 과다해도 손실을 320 → 33 ms 로 줄인다.
  가용 코어를 예측할 수 없는 환경(공유 컨테이너, 다른 노드와 경합하는 차량)에서 유용하다

노드 끝단 확인 (`OMP_WAIT_POLICY=passive`, bag 재생 41 초):

```
[INFO] 지연 중앙값 45.1 ms (추론 43.8) p95 90.2 / 예산 66.7 ms      ← WARN 아니라 INFO
처리 프레임 288 / 카메라 약 300 (96%) · dropped 0
```

**`.pt` 로 바꿀 이유는 없다.** 스레드를 바로잡고 공정하게 비교하면 ncnn 이 2.7 배 빠르다 —
primer §3 의 공식 Pi 5 벤치마크(@640 에서 NCNN 67 ms vs PyTorch 299 ms)와 방향이 같다.

| 백엔드 | 잘못된 설정(스레드 과다) | 바로잡은 뒤 |
|---|---|---|
| ncnn | 360 ms | **23.5 ms** |
| `.pt` (torch CPU) | 228 ms | 62.8 ms |

잘못된 설정에서는 `.pt` 가 더 빨라 **보인다**(torch/oneDNN 이 스핀을 덜 한다). 그 상태로
백엔드를 갈아타면 오히려 2.7 배 손해다.

#### Raspberry Pi 5 예상

차량은 Pi 5 (8 GB, Cortex-A76 4 코어 @2.4 GHz)다. 두 근거를 교차하면:

| 근거 | 값 |
|---|---|
| 공식 Pi 5, YOLO26n **@640**, NCNN (primer §3) | 67 ms |
| @320 은 픽셀 1/4 → 대략 | 20~30 ms |
| 이 컨테이너(Neoverse-V1, **약 1 코어**, @320, 스레드 1) | 21.4 ms |

**Pi 5 에서 30~60 ms 로 예산 안**이 될 것으로 본다. 다만 여유가 크지 않고, **차량에서는
PhysiCar 스택·판제·제어가 같은 4 코어를 나눠 쓴다** — 즉 검출기가 받는 코어는 4 보다 작다.
`ncnn_threads: 4` 를 그대로 두면 이 컨테이너에서 본 것과 똑같이 무너질 수 있다.

08-25 실차에서 확인할 것:

1. `ncnn_threads` **1 / 2 / 4** 를 다른 노드를 모두 띄운 상태에서 각각 재고 최적값을 고정한다
2. `OMP_WAIT_POLICY=passive` 유무도 함께 — 안전망이 필요한지 판단한다
3. median 뿐 아니라 **p95** 를 본다(여기서는 median 45 ms 인데 p95 가 73~103 ms 였다)
4. 한가한 Pi 에서 잰 값은 의미가 적다 — 반드시 전체 스택을 띄운 상태로 잰다

> **이 컨테이너에서 검출기를 돌릴 때는 `ncnn_threads: 1`** 이 맞다(실효 1 코어). `config/sim/
> detector.yaml` 의 기본값 4 는 "코어 4개를 온전히 쓸 수 있는 시뮬 PC"를 가정한 값이라,
> 주최측 공유 Codespace 에서는 320 ms 가 된다. 프로파일 기본값을 바꾸든, 실행할 때
> `-p ncnn_threads:=1` 로 덮든 하나는 해야 한다.


## 7. 신호등 인식 거리 상한 재기 + 게이트 구조 (2026-08-24)

학습은 2 m 까지만 했지만 **실제로 어디까지 검출되는지는 재봐야 안다.** 그래서 검출 보고에는
제한을 걸지 않고, 신뢰 여부만 따로 게이트한다.

### 7.1 게이트 세 겹

| 게이트 | 기본값 | 무엇을 막나 |
|---|---:|---|
| `min_box_px_light` | **4 px (7.1 m)** | 사실상 없음 — **rqt 로 상한을 보려고 열어 뒀다** |
| `traffic_color_min_px` | 25 px (1.1 m) | 색을 믿지 않는다. 정답 대조에서 15~25 px 는 정답률 35.8% |
| `traffic_confirm_min_px` | 30 px (0.95 m) | 래치를 걸지 않는다. **되돌릴 수 없으므로 가장 엄격** |

박스가 25 px 미만이면 **"보이지만 색은 모름"** 이다. 진단에 `color_gate: too_small` 로 남는다 —
"신호등이 아예 안 보임"(`no_light_detected`)과 다르고 대응도 다르다.

### 7.2 rqt 로 상한 읽기

```bash
ros2 launch amet_bringup detector.launch.py profile:=sim \
  model_path:=$PWD/models/object_detection/v15_refined/best_ncnn_model \
  ncnn_threads:=2             # 시뮬과 같이 돌 때 (기본 0 = 자동)

ros2 run rqt_image_view rqt_image_view /amet_detector/debug/compressed
```

> **정정 (2026-08-23).** 여기 적혀 있던 `-p ncnn_threads:=1` 은 두 가지가 틀렸다.
> `ros2 launch` 에는 `-p` 옵션이 없고(`ros2 run` 것이다), `ncnn_threads` 는 launch 인자로
> 선언돼 있지도 않았다 — 지금은 선언했으니 `ncnn_threads:=N` 으로 쓴다. 실측으로는
> 시뮬이 같이 도는 상태에서 **4 스레드 36.7 ms / 2 스레드 30.5 ms** 로 둘 다 예산
> 66.7 ms 안이다(§8).

디버그 이미지는 **모든 검출**을 그리고 박스마다 `클래스 conf 크기px 거리m` 을 찍는다.

* **굵은 실선** — 보고 게이트 통과 (판단에 쓰임)
* **어두운 가는 선** — 통과 못 함 (검출은 됐지만 안 씀)

신호등에서 뒤로 물러나며 **박스가 몇 px 에서 사라지는지**를 보면 그게 상한이다.
숫자가 필요하면 진단 토픽을 본다:

```bash
ros2 topic echo /amet_detector/traffic_diag
# {"visible":true,"box_h_px":41.2,"est_range_m":0.69,"det_conf":0.93,
#  "led_pixels":268,"led_fraction":0.31,"ratios":{"RED":0.0,"GREEN":0.97,"YELLOW":0.02},
#  "reason":"ok","color_gate":"pass","state":"GREEN","confirmed":true,"green_flag":true}
```

`reason` 이 왜 UNKNOWN 인지 말해 준다 — `no_lit_pixels`(임계가 높다) /
`colors_ambiguous`(배경이 들어온다) / `box_below_color_gate`(작다) 는 대응이 각각 다르다.
**실차 재보정은 이걸 보고 10 분이면 된다.**

### 7.3 출발 신호

`/traffic_light/green_flag` (Bool, **latched**) — 원태 노드와 같은 토픽 이름이라 어느 쪽이
돌든 판제 코드는 그대로다. TRANSIENT_LOCAL 이라 늦게 구독해도 놓치지 않는다.

래치 조건은 **세 개를 모두** 통과해야 한다: 색 신뢰 크기(25 px) + 확정 크기(30 px) +
연속 3 프레임 GREEN. 잘못된 GO 는 10 초 패널티이고 래치는 되돌릴 수 없다.
정답 대조 1972 프레임에서 **`RED→GREEN` 오판은 0 건**이었다.

> YELLOW 는 남겨 둔다. 시뮬에 실제로 있고(red 287 / green 1483 / **yellow 15**)
> green→yellow→red 전환에 나타난다. 출발 판단은 GREEN 만 보므로 무해하다 —
> 악영향이 관찰되면 그때 뺀다.

## 8. 지연 대책 — 환경을 스스로 읽는다 (2026-08-24)

§6.6 에서 원인이 **NCNN 스레드 수 × 대기 정책**으로 확정됐다. 문제는 **차량에서 가용 코어를
미리 알 수 없다**는 것이다 — PhysiCar 스택·판제·제어가 같이 돌고 부하가 시시각각 변한다.
그래서 설정값을 박지 않고 실행 시점에 센다.

### 8.1 `ncnn_threads: 0` — 자동

`cpu_budget.effective_cpus()` 가 세 가지를 보고 **가장 작은 값**을 쓴다.

| 근거 | 무엇을 잡나 |
|---|---|
| `sched_getaffinity` | `taskset`·cpuset 으로 묶인 경우 |
| cgroup v2 `cpu.max` / v1 `cpu.cfs_quota_us` | 컨테이너 CPU 할당량 |
| `os.cpu_count()` | 물리 코어 |

부하(load average)는 **보지 않는다** — 변동이 커서 스레드 수를 흔들면 오히려 나쁘다.
상한을 정확히 아는 것이 목적이고, 그보다 적게 쓸지는 정책이다.

숫자를 직접 주면 그걸 쓰되, **가용 코어보다 많으면 경고한다.**

```text
[WARN] ncnn_threads=4 가 가용 코어 1 보다 많다 — 스핀 대기로 수 배 느려질 수 있다
       (근거 {'os_cpu_count': 8, 'affinity': 8, 'cgroup_limit': 1.0, 'chosen': 1})
```

이 경고가 뜨면 §6.6 의 320 ms 상황이다. `ncnn_threads: 0` 으로 두면 안 뜬다.

### 8.2 `OMP_WAIT_POLICY=passive` — 안전망

launch 파일이 설정한다. **OpenMP 는 라이브러리 로드 시점에 이 값을 읽으므로** 프로세스가
시작된 뒤에는 못 바꾼다 — `ros2 run` 으로 직접 띄우면 빠지고, 노드가 경고를 낸다.

| 스레드 / 실효 코어 | active (기본) | **passive** |
|---|---:|---:|
| 4 / 1 | 320~360 ms | **33.5 ms** |
| 1 / 1 | 21.4 ms | 22.5 ms |

**맞을 때 손해가 1 ms, 틀렸을 때 이득이 290 ms 다.** 비대칭이 커서 기본으로 깐다.
스레드 자동 감지가 틀릴 여지(예: cgroup 없이 부하만 높은 경우)를 덮는 보험이다.

```bash
# 끄고 비교하려면
ros2 launch amet_bringup detector.launch.py profile:=sim omp_wait_policy:=active
```

### 8.3 확인 방법

`~/latency` JSON 에 적용된 값이 함께 나온다 — 설정이 실제로 먹었는지 여기서 본다.

```json
{"processed_fps": 14.8, "keep_ratio": 0.99, "total_ms_median": 22.1,
 "ncnn_threads": 4, "omp_wait_policy": "passive", "budget_ms": 66.7}
```

### 8.4 라즈베리 파이에서 예상되는 것

Pi 5 는 **Cortex-A76 4 코어**다. 이 두 대책이 다루는 것과 다루지 못하는 것을 구분해 둔다.

| | 대책이 있나 |
|---|---|
| 컨테이너·cpuset 으로 코어가 묶임 | ✅ 자동 감지 |
| 다른 노드가 코어를 점유 (부하) | ⚠️ **감지 못 한다** — cgroup 이 없으면 4 로 보인다. `passive` 가 완화하지만 근본 해결은 스레드를 2~3 으로 낮추는 것 |
| A76 이 x86 보다 느림 | ❌ 대책 없음 — 실측만이 답 |

그래서 08-25 실측은 **반드시 다른 노드를 모두 띄운 상태**에서 한다.
한가한 Pi 에서 잰 값은 대회 상황을 대표하지 못한다.

확인 순서:

1. `ncnn_threads: 0` 으로 띄우고 로그의 자동 감지 값을 본다 (4 로 나올 가능성이 높다)
2. `processed_fps` 가 14 이상인가
3. 14 미만이면 `ncnn_threads` 를 3 → 2 → 1 로 낮추며 다시 본다
4. 그래도 모자라면 해상도 export 를 바꾼다(`detect-cones_v10_256_ncnn_model` 등).
   **`imgsz` 파라미터만 바꾸는 것은 효과가 없다** — 입력 크기가 export 에 박혀 있다

## 9. v12 손주행 검증과 콘 재배치 수집 (2026-08-23)

`v12_refined` 를 시뮬에 올려 **카메라 틸트 15°**·VNC 육안 확인·손주행 녹화까지 한 번에
돌렸다. 결과는 "전반적으로 잘 작동" — 신호등 bbox 는 패널에 꼭 맞고(§6.5 ②의 수정이
효과가 있었다), 콘도 인식 거리 안에서는 핏하다. 남은 어긋남 하나의 원인을 아래에서 확정했다.

### 9.1 콘이 근거리·측면에서 bbox 가 콘보다 커지는 원인

**카메라 장착 위치 때문이 아니다.** 그 가설부터 확인했는데, `camera_projection.py` 는 이미
장착 지오메트리를 반영한다 — `CAMERA_TILT_PIVOT (0.075, 0, 0.1325)`, `CAMERA_TILT_ARM
(0.030, 0, 0.014)`, 그리고 `base_to_optical()` 이 `camera_position_for_pitch(pitch)` 를
빼고 있다. 로봇 중심에서 재고 있는 게 아니다.

진짜 원인은 **콘의 collision 이 박스**라는 것이다. 라벨은 `0.18 × 0.18 × 0.38` **직육면체**의
8 정점을 투영해 만드는데, 눈에 보이는 메쉬는 **원뿔**이다(정점 100개, z −0.19~+0.19 실측).
직육면체는 원뿔을 감싸는 최소 상자이므로 라벨은 항상 실루엣보다 크고, **가까울수록 원근
차이가 커진다.**

| 거리 | yaw | 박스 라벨 (w×h px) | 메쉬 실루엣 (w×h px) | 폭 과대 | 높이 과대 |
|---:|---:|---|---|---:|---:|
| 0.8 m | 0° | 73.9 × 152.6 | 59.3 × 138.8 | **1.25x** | 1.10x |
| 0.8 m | 45° | 88.8 × 163.5 | 73.5 × 141.7 | **1.21x** | 1.15x |
| 1.5 m | 0° | 31.0 × 66.5 | 28.2 × 64.0 | 1.10x | 1.04x |
| 3.0 m | 0° | 13.9 × 30.3 | 13.3 × 29.8 | 1.04x | 1.02x |
| 5.0 m | 0° | 8.0 × 17.6 | 7.8 × 17.4 | 1.02x | 1.01x |

3 m 밖에서 4% 이하이므로 **원거리 어긋남과는 무관한 별개 현상**이다(그쪽은 §6.5 의 왜곡·필터
한계). 모델은 라벨을 충실히 재현했을 뿐이다 — 신호등 ②와 같은 구조의 문제다.

**고치는 방향:** 8 정점 대신 **원뿔 실루엣**을 투영한다. 밑면 반지름 0.09, 높이 0.38 의
원뿔이므로 꼭짓점 1개 + 밑면 원 둘레를 샘플링하면 해석적으로 끝난다. 신호등을 패널 기하로
바꿨던 것(학습 runbook §24)과 같은 작업이고, 시뮬 전 세션이 일관되게 좁아진다.

### 9.2 콘 배치는 공식이 있다 — 재배치·원복 방법

기본 6개를 역산해 보면 전부 같은 규칙이다. **"한쪽만 지나갈 수 있게 치우친 단독 콘"** 이고,
슬라럼처럼 촘촘하지 않다.

| | 값 |
|---|---|
| 횡오프셋 | ±0.176~0.183 m |
| 좁은 쪽 여유 | 0.077~0.084 m → 차폭 0.195 m 로 **통과 불가** |
| 넓은 쪽 여유 | 0.436~0.443 m → 통과 가능 |
| 위치 | 센터라인 s = 9.1 / 10.5 / 14.3 / 19.1 / 25.1 / 29.1 m |

도로 반폭이 구간마다 다르므로(0.350~0.4375) 좌표를 그대로 옮기면 안 된다. **좁은 쪽 여유를
0.080 m 로 고정**하는 식으로 일반화한다 — 콘을 도로 경계에 정확히 붙이는 것과 같다.

```
L = (좌경계 - 0.09 - 0.080)      # 콘을 좌측에 둘 때. 0.09 는 콘 반폭
x = wp.x - sin(heading)*L,  y = wp.y + cos(heading)*L
```

경계는 `config/world/<id>/route.json` 의 `inner`/`outer` 를 waypoint 헤딩 기준 횡거리로
바꿔 쓴다. 옮기는 것은 텔레포트 API 다(gz 로 새로 스폰하면 정답 기하에 안 들어온다).

```bash
curl -X POST -H 'Content-Type: application/json' -d '{"x":1.684,"y":1.069}' \
  http://localhost/sim/api/models/cone1/pose

curl -X POST http://localhost/sim/api/reset      # 기본 배치로 원복 (차량 위치도 초기화)
```

**주의 두 개.** ① 최소회전반경(0.4945 m)보다 급한 코너(이 트랙에는 R 0.22~0.26 m 구간이
있다)에 놓으면 주행이 불가능해진다 — R ≥ 0.75 m 인 곳만 쓰고, 코너에서는 **넓은 쪽이
인코스**가 되게 잡는다. ② 시뮬은 팀 공용이다. 배치를 바꿨으면 팀에 알리고 끝나면 `reset`
한다. 세션 `meta.json` 의 `SCENARIO` 에 **좌표를 적어 두면** 나중에 그 bag 이 어떤 배치였는지
추적된다(정답 토픽에도 남지만 사람이 먼저 읽는 건 시나리오다).

### 9.3 이날 녹화한 4 세션

전부 **18 토픽**이다 — 기존 13 개에 검출기 출력 5 개(`/amet/perception/state`,
`traffic_diag`, `latency`, `debug/compressed`, `green_flag`)를 더했다. `record_session.sh` 에
`EXTRA_TOPICS` 를 넣어서 필수 목록은 건드리지 않고 추가만 한다.

```bash
EXTRA_TOPICS="/amet/perception/state /amet_detector/traffic_diag /amet_detector/latency \
/amet_detector/debug/compressed /traffic_light/green_flag" \
TAG=... SCENARIO="..." ./tools/perception/data_collection/record_session.sh
```

| 세션 | 길이 | 프레임 | 무엇을 담았나 |
|---|---:|---:|---|
| `20260823_204456_detector_v12_red2green` | 101 s | 1477 | v12 첫 손주행. 적→녹 출발 |
| `20260823_210216_light_sweep` | 120 s | 1731 | 신호등 색을 바꿔가며 (green→yellow→red 포함) |
| `20260823_212102_weave_slalom` | 121 s | 1764 | 긴 직선에 콘 6개 슬라럼(간격 1.3 m, 횡 ±0.26). **박스 겹침 = NMS 검증** |
| `20260823_213506_cones_scattered` | 98 s | 1409 | 콘 6개를 트랙 전반에 분산(기본 방식). 코너 포함 |

두 콘 세션의 차이가 중요하다. 슬라럼은 콘이 한 직선에 모여 있어 **콘이 보이는 프레임이
51%** 였는데, 분산 배치는 **86%** 다. 라벨 밀도로는 분산이 낫고, 슬라럼은 겹침·좁은 간격이라는
다른 목적이 있다. 둘 다 남긴다.

분산 세션은 6개 콘 전부에 **0.21~0.40 m 까지 접근**했고 `≤1 m` 프레임이 콘마다 74~235 개다 —
9.1 의 근거리 과대(1.21~1.25x)를 재는 표본이 여기 있다.

### 9.4 녹화가 쓸 만한지 bag 만 보고 판정하기

`check_bag.py` 는 "라벨을 만들 수 있나"(필수 토픽·시계 정합)를 보고, 새로 넣은
`session_report.py` 는 **"무엇이 담겼나"** 를 본다.

```bash
python3 tools/perception/data_collection/session_report.py data/sessions/<세션>
```

랩 완주(shoelace 면적 +35.56 m² 기준), 콘별 접근 거리 표본, 검출률, 신호등 색 전환 시각,
지연을 한 화면에 낸다. 프레임 수만 정상인데 실제로는 반 바퀴만 돈 세션을 **로컬로 600 MB
옮기기 전에** 걸러낸다. 실제로 `start_line_light` 세션은 `랩 0.01` 로 나오는데, 그건
정지 수집이라 의도된 것이다 — 경고는 판단 재료이고 실패 판정이 아니다.

### 9.5 `detector.launch.py` 가 뜨지 않던 버그

```
LaunchConfiguration 'omp_wait_policy' does not exist
```

`SetEnvironmentVariable("OMP_WAIT_POLICY", LaunchConfiguration("omp_wait_policy"))` 가
그 인자의 `DeclareLaunchArgument` **앞에** 있었다. launch 는 리스트를 순서대로 처리하므로
선언 전에 참조하면 실패한다. 두 줄을 맞바꿔 고쳤고, 같이 `ncnn_threads` 인자도 노출했다
(§8.4 가 3→2→1 로 낮추라고 하는데 인자가 없어서 yaml 을 고쳐야 했다).

`ros2 run` 으로는 파라미터를 직접 주니 이 버그를 만나지 않는다. 그래서 §6~§8 실측은
`ros2 run` 으로 돌았고 버그가 드러나지 않았다 — **문서에 적어 둔 명령은 실제로 한 번
실행해 봐야 한다.**

## 10. CV 임계 재보정 — 실차 첫날용 (2026-08-24)

`bev.py` 의 도로 마스크는 **BGR inRange** 다(`ROAD_R/G/B_LOW/HIGH`). BGR 은 조도·화이트
밸런스에 가장 취약한 표현인데 실차 카메라는 **IR-cut 이 없고 AWB 가 켜져 있다**.
시뮬에서 맞춘 값이 실차에서 맞을 이유가 없다.

```bash
# 1) 실차에서 한 바퀴 녹화한 뒤, 현재 임계로 마스크를 그려 본다
python3 tools/perception/opencv/tune_bev_thresholds.py preview \
    --bag data/sessions/<실차세션>/bag --out /tmp/bev_preview.jpg

# 2) 축별로 쓸어 본다
python3 tools/perception/opencv/tune_bev_thresholds.py sweep --bag ... --target road
python3 tools/perception/opencv/tune_bev_thresholds.py sweep --bag ... --target yellow
```

ROS 없이 돈다(`bag_reader`). 임계는 `bev.py` 에서 읽어 오므로 두 곳이 어긋나지 않는다.

### 10.1 정답 없이 무엇으로 고르나

실차에는 정답 마스크가 없다. 정답 없이도 믿을 수 있는 세 가지를 본다.

| 지표 | 뜻 | 왜 |
|---|---|---|
| **seed 도달률** | 차 바로 앞(하단 중앙)이 도로로 잡히는 프레임 비율 | 여기가 비면 그 프레임은 주행 불가로 판정된다. **가장 중요** |
| 연결 면적 | 도로가 한 덩어리로 이어지는가 | 조각나면 경계가 튄다 |
| 변동계수 | 같은 주행에서 면적이 출렁이는가 | 임계가 경계에 걸쳐 있다는 뜻 |

**값 하나를 맞히는 게 아니라 좋은 구간이 넓은지를 본다.** 시뮬 실측 예:

```text
ROAD_G_HIGH   seed 도달   면적    변동
        55       20%     0.000   2.08   <- 무너진다
        70       90%     0.469   0.39
        85       90%     0.471   0.39   <- 현재
       130       90%     0.491   0.41
```

70~130 이 평평하므로 현재 85 는 아래쪽 여유가 15, 위쪽이 45 다. 실차에서 이 표가
좁아지면(평평 구간이 20 이하) **그 임계는 위험하다** — BGR 대신 다른 신호를 찾아야 한다.

### 10.2 GUI 트랙바를 쓰지 않는 이유

`external/2026-SMH` 의 `scripts/vision_tune/` 에 성숙한 트랙바 툴킷이 있다(39 파일).
가져오지 않은 이유는 두 가지다 — 그쪽 트랙 의미(fork·dash·lane)가 우리와 다르고,
**VNC·SSH 에서 트랙바는 느리고 기록이 안 남는다.** 표로 내면 그대로 커밋해서 근거가 된다.
신호등 HSV 를 그렇게 잡았고 한 번에 답이 나왔다(학습 runbook §21).

## 11. 신호등 색이 카메라에 반영되지 않는다 (2026-08-24, 시뮬 쪽 문제)

**`POST /sim/api/traffic_lights/<name>` 이 `/camera/image_raw` 에 반영되지 않는 경우가 있다.**
웹 뷰어에서는 색이 바뀌는데 ROS 카메라 이미지는 그대로다. 뷰어를 근거로 삼으면 안 된다.

실측 (차량 출발선 정지, 원본 프레임의 램프 영역 픽셀을 직접 셈):

| POST | `/sim/api/traffic_lights` | 카메라 점등 픽셀 |
|---|---|---|
| red | red | GREEN 550 px |
| green | green | GREEN 550 px |
| red | red | GREEN 550 px |

같은 세 프레임에서 `traffic_diag` 도 `G=1.00` 고정이었다. 18 초 녹화에서 정답은
red→green→yellow 로 바뀌는데 이미지는 한 번도 변하지 않았다.

### 왜 정답이 틀린 값이 되나

시뮬은 색 변경을 **램프색이 구워진 SDF 변형 모델을 remove + create** 하는 방식으로 한다
(`sim_api.py:_apply_light_state`). 문제는 상태를 먼저 커밋한다는 것이다.

```python
_lights[name] = sig                          # 상태를 먼저 커밋
if not _apply_light_state(world, name, sig): # 재스폰
    return False, sig, "state change failed" # 롤백하지 않는다
```

`green→red`(노랑 경유) 경로는 반환값조차 확인하지 않는다.

```python
_lights[name] = sig
_apply_light_state(world, name, sig)          # 반환값 무시
logging.info("light %s: yellow -> %s", ...)   # 실패해도 성공처럼 기록
```

그래서 gz **센서** 렌더 씬이 교체를 반영하지 못하면 **API·정답만 새 색이 되고 이미지는 옛
색으로 남는다.** `sim_truth_publisher` 가 그 API 를 재발행하므로 **bag 의 정답이 틀린다** —
검출기는 맞게 봤는데 `validate_sim.py` 가 거짓 GO 로 판정한다. 조도 슬라이더가 gz 센서
렌더에 닿지 않는 것과 같은 계열이다(CLAUDE.md "카메라").

`/sim/api/reset` 은 주석에 *"Light STATES are preserved"* 라고 못 박혀 있어 **멈춘 램프를
되돌리지 못한다.** 시뮬은 대회 제공물이라 우리가 고칠 수 없다(임의 변경은 실격).

### 대응

**녹화 전에 카메라를 근거로 정답을 맞춘다.** `record_session.sh` 가 자동으로 대조한다
(`light_consistency.py`) — 어긋나면 녹화를 거부하고, 신호등이 멀어 검출기가 색을 확신하지
못할 때는 건너뛴다(콘 장면을 막지 않는다).

```
신호등 정답·카메라 대조 중...
  카메라 GREEN = 정답 GREEN
```

어긋났을 때는 **카메라가 보고 있는 색을 POST** 해서 정답을 이미지에 맞춘다. 색을 바꾸는 게
아니라 **정답을 고치는 것**이고, 이러면 bag 이 내부적으로 정합한다.

```bash
curl -X POST -H 'Content-Type: application/json' -d '{"state":"green"}' \
  http://localhost/sim/api/traffic_lights/light1
```

색 **전환**이 필요한 장면(거짓 GO·출발 래치 검증)은 이 상태에서 시뮬로 만들 수 없다.
대신 **08-23 세션을 새 모델로 재생**한다 — 같은 입력이라 v12 와 직접 비교되고, 시뮬의
렌더 문제를 통째로 우회한다(§6.5의 격리 도메인 재생).

```bash
ROS_DOMAIN_ID=42 ros2 launch amet_bringup detector.launch.py profile:=sim \
  model_path:=$PWD/models/object_detection/v15_refined/best_ncnn_model
ROS_DOMAIN_ID=42 ros2 bag play data/sessions/20260823_204456_detector_v12_red2green/bag \
  --clock </dev/null
```

### 검출기 출력이 빠진 채 녹화되는 것도 막는다

같은 날 `EXTRA_TOPICS` 를 export 한 셸이 아닌 곳에서 실행해 **세션 3개를 검출기 토픽 없이**
녹화했다(주행은 정상, 13 토픽). `validate_sim.py` 가 쓸 수 없어 전부 버렸다. 이제
검출기가 떠 있는데 그 출력이 녹화 목록에 없으면 거부한다.

```
ERROR: 검출기가 떠 있는데 그 출력이 녹화 목록에 없다.
  EXTRA_TOPICS 를 녹화 명령과 같은 줄에 주세요 (export 는 셸을 옮기면 날아갑니다).
```

넘기려면 `SKIP_DETECTOR_CHECK=1` / `SKIP_LIGHT_CHECK=1`.

### 자율주행 상태로 녹화하기

손주행과 자율주행은 궤적 분포가 다르다(자율은 라인이 일정하고 코너 진입이 반복적). 둘 다
모은다. 자율 스택은 세 노드가 필요하고 **차로 인지(`bev.py`)가 멈추면 차가 서기만 한다** —
`planning_lane` 이 0 Hz 면 그걸 먼저 확인한다(2026-08-24 에 CPU 0.0% 로 멈춰 있었다).

```bash
ros2 run amet_lidar_perception lidar_obstacle_node --ros-args \
  --params-file install/amet_bringup/share/amet_bringup/config/system.yaml
python3 src/amet_perception/amet_perception/opencv/bev.py     # /amet/perception/planning_lane
ros2 run amet_planning_control control_node --ros-args \
  --params-file install/amet_bringup/share/amet_bringup/config/system.yaml \
  -p minimum_confidence:=0.0 -p input_timeout_sec:=1.5 -p enable_motion:=true
```

제어 노드를 죽이면 **잔여 명령으로 차가 천천히 계속 돈다**(90 초에 26°). 정지시키려면
`/cmd_vel` 에 0 을 몇 번 쏘고 나서 텔레포트한다 — 안 그러면 텔레포트가 곧 흐트러진다.

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.0}, angular: {z: 0.0}}'
```

### 11.1 카메라·정답 시계 점검 (녹화 전)

`check_bag.py` 가 같은 것을 보지만 **녹화가 끝난 뒤**다. 2026-08-24 에 정답 재발행 노드를
**`--params-file` 없이** 띄워 `use_sim_time` 이 기본값 false 로 돌았다.

```
/clock                              header 3119.070   sim
/camera/image_raw/compressed        header 3119.095   sim
/joint_states                       header 3119.105   sim
/odom                               header 3119.100   sim
/sim_truth_publisher/vehicle_pose   header 1787560227.456   ← 시스템 시계
```

정답 pose 만 시스템 시계로 찍혀 **시작 시각 차이 −1787557108 s** 가 됐다. 130 초를 녹화한
뒤에야 알았고, 자동 라벨도 `validate_sim.py` 의 pose 매칭(60 ms 허용)도 전부 실패하는
bag 이었다. 프레임 수·검출률·지연은 전부 정상으로 보이기 때문에 눈으로는 못 잡는다.

**파라미터 파일을 빠뜨리지 않는다** — `use_sim_time: true` 가 거기 있다.

```bash
ros2 run amet_perception sim_truth_publisher --ros-args --params-file config/system.yaml
ros2 run amet_perception camera_pose_hold    --ros-args --params-file config/system.yaml
```

이제 `record_session.sh` 가 녹화 전에 두 stamp 를 직접 비교한다(`clock_check.py`).

```
카메라·정답 시계 대조 중...
  같은 시계 (차이 -30 ms)
```

넘기려면 `SKIP_CLOCK_CHECK=1`.

### 11.2 백그라운드로 녹화할 때 SIGINT 는 듣지 않는다

`record_session.sh` 를 `&` 로 띄우면 `ros2 bag record` 가 **SIGINT 를 무시한다**(프로세스
그룹이 분리돼 키보드 처리가 꺼진 상태 — U3 와 같은 계열). `kill -INT` 를 프로세스와
프로세스그룹 양쪽에 보내도 계속 녹화했다. **`SIGTERM` 은 정상 마감한다** — `metadata.yaml`
이 제대로 쓰인다.

```bash
kill -TERM <ros2 bag record PID>     # metadata.yaml 까지 정상 기록됨
```

대화형으로 쓸 때는 Ctrl+C 가 정상 동작하므로 이 문제는 없다. 자동화 스크립트에서만
주의한다 — **INT 가 안 먹는다고 방치하면 bag 이 계속 커진다**(실제로 1~2 랩 의도가 3 랩
698 MB 가 됐다).

---

## 12. 시뮬 통합 검증 — 합격/불합격을 도구가 낸다 (2026-08-24)

`val mAP` 는 **모델**을 재고 이건 **파이프라인**을 잰다. 둘은 다르다. mAP 0.97 인
모델이라도 방위 부호가 뒤집혀 있거나, 지연이 예산을 넘거나, 지난 주행의 출발 래치가
살아 있으면 주행은 실패한다 — 그리고 그 셋 중 어느 것도 mAP 에 나타나지 않는다.

### 12.1 왜 bag 하나로 다 되나

녹화한 bag 안에 **검출기 출력과 시뮬 정답이 같이** 들어 있다.

| 검출기 | 정답 |
|---|---|
| `/amet/perception/state` | `/sim_truth_publisher/objects` |
| `/amet_detector/latency` | `/sim_truth_publisher/vehicle_pose` |
| `/traffic_light/green_flag` | `/sim_truth_publisher/traffic_lights` |

같은 레코더가 같은 시계로 기록했으므로 추가 실행 없이 대조된다. 그래서 판정 도구는
**ROS 없이 학습 PC 에서도** 돈다(`bag_reader`).

### 12.2 절차

```bash
# 1) 검출기를 띄운 채 녹화한다 (§6 과 같다)
ros2 launch amet_bringup detector.launch.py profile:=sim \
    model_path:=$PWD/models/object_detection/v15_refined/best_ncnn_model
./tools/perception/data_collection/record_session.sh          # TAG=v15_validate

# 2) 판정한다. 종료코드 0 이 합격이다
python3 tools/perception/validate_sim.py data/sessions/<세션>/bag

# 모델 두 개를 같은 기준으로 비교
python3 tools/perception/validate_sim.py A/bag B/bag --label v12 --label v15
```

무엇을 녹화하나 — **한 세션에 다 담을 필요는 없다.** 항목마다 필요한 장면이 다르다.

| 세션 | 무엇을 위해 | 어떻게 |
|---|---|---|
| `start_line` | 거짓 GO·래치·GREEN 반응 | 출발선에 세우고 빨강 → 초록 한 번, 30 초 |
| `slalom` | 방위 부호·거리·근거리 recall | 콘 사이를 천천히 좌우로 |
| `scattered` | 유령 검출 | 콘을 흩어 놓고 한 바퀴 |

콘을 **주행 중에 옮기지 않는다.** 물체 정답은 5 Hz 라, 움직이는 콘은 방위·거리 오차에
지연분이 섞인다. 도구가 이걸 감지하면 경고한다.

### 12.3 판정 항목과 근거

| 항목 | 기준 | 왜 이 값인가 |
|---|---|---|
| 지연 중앙값 | ≤ 66.7 ms | 15 fps 프레임 예산 |
| 지연 p95 | ≤ 100 ms | 예산을 넘어도 되지만 한도가 있다 |
| 흘린 프레임 | 0 | 한 장이라도 흘리면 추론이 못 따라가는 것 |
| 처리 fps | ≥ 13 | 카메라 15 fps 대비 |
| **방위 부호** | 그대로가 뒤집은 것보다 정확 | 뒤집히면 조향이 반대로 나간다 |
| 방위 오차 | ≤ 5 deg | 콘 회피 판단에 쓰는 값 |
| 거리 오차 (3 m 이내) | ≤ 0.6 m | 아래 11.4 |
| 콘 recall (3 m 이내) | ≥ 0.95 | 놓치면 충돌 |
| **거짓 GO** | 0 | 10 초 패널티 |
| green_flag 래치 | 하강 0 | 출발 도중 판제가 멈춘다 |
| **green_flag 이월** | 정답 GREEN 이후에 상승 | 아래 11.5 |

부호 판정은 **뒤집어 보고 더 나은지**로 한다. "가장 가까운 콘"으로 정답을 고정하면
비슷한 거리의 콘이 양옆에 있을 때 짝이 어긋나 부호가 틀린 것처럼 보인다 — 실제로
v12 에서 10.8% 가 그렇게 나와 한 번 오진했다. 거울상 대조는 짝짓기와 무관하다.

### 12.4 거리는 **판정하지 않는다** — 우리 정답이 먼저 틀린다

처음엔 거리 오차를 게이트로 썼다. 그리고 **v15 를 오진했다.**

자율주행 랩에서 "1.5~3 m 편향 +1.3 m" 가 나와 "v15 가 콘 박스를 타이트하게 잡으면서
아랫변이 올라가 거리가 과대추정된다"고 결론냈다. 근거도 갖췄다 — 콘이 하나만 보이는
프레임으로 좁혀도 편향이 남았고, PyTorch 와 NCNN 이 같은 값을 냈으니 배포 경로 문제도
아니었다.

**틀렸다.** 확대 오버레이를 그려 보니 v15 박스는 콘에 정확히 맞고, **우리 정답 투영이**
어긋나 있었다. 재고 있던 것이 모델 오차가 아니라 우리 투영 오차였다.

원인 두 가지:

* 이 도구의 정답은 `generate_labels` 가 쓰는 **카메라 지연 보정을 적용하지 않는다.**
* 지연을 0~160 ms 로 쓸어도 **가로 ~6.6 px 상수 오프셋**이 남는다. 지연으로 설명되지
  않는 잔차이고, `bev.py` 의 경험적 17 deg·`ROW_OFFSET_MEASURED_PX = -6.5` 와 같은
  계열로 보인다(§12.5 아래 주석).

그래서 거리는 **참고값으로만 출력한다.** 정답이 틀렸을 때 모델을 탓하는 게이트는
없는 것만 못하다.

구간별 값도 같이 낸다 — 지면 가정 거리는 원거리에서 구조적으로 발산하기 때문이다
(`light_sweep` 에서 원거리만 있을 때 중앙값 22.5 m). 판제에 `cone_range_m` 을 3 m 밖에서
쓰지 않는 근거는 그대로 유효하다.

**교훈:** 자동 판정 도구는 자기 정답이 맞다고 가정한다. 그 가정이 깨지면 도구는
조용히 틀린 결론을 낸다. **눈으로 한 장 확인하는 절차를 게이트 위에 둔다.**

### 12.5 출발 래치가 지난 주행에서 넘어온다 ★

`/traffic_light/green_flag` 는 `TRANSIENT_LOCAL` 이다. 늦게 붙는 구독자가 마지막
표본을 즉시 받게 하려던 것인데, **검출기를 재시작하지 않고 두 번째 주행을 하면 그
표본이 지난 주행의 `true`** 다.

2026-08-23 `light_sweep` bag 에 그대로 찍혀 있었다 — 정답이 111 초 내내 RED 인데
`green_flag` 는 t≈0 에 `true` 하나뿐이었다. 판제가 그때 붙었으면 빨간불에 출발했다.

대책 두 가지. **주행마다 ①을 한다. ②는 안전망이다.**

```bash
# ① 주행 사이에 검출기를 재시작한다 (가장 확실하다)

# ② 재시작 없이 래치만 푼다
ros2 topic pub --once /amet_detector/reset_green_flag std_msgs/msg/Empty {}
```

판정 도구의 `green_flag 이월 없음` 항목이 이걸 잡는다. **실차 주행 전에 반드시
한 번 돌린다** — 예선에서 이게 나오면 되돌릴 방법이 없다.

### 12.6 기준선 (v12_refined, 2026-08-23 세션)

새 모델은 이 값과 비교한다.

| | red2green | weave_slalom | cones_scattered |
|---|---|---|---|
| 지연 중앙값 | 30.6 ms | 31.4 ms | 33.4 ms |
| 방위 오차 | 0.40 deg | 0.56 deg | 0.55 deg |
| 거리 오차 (≤3 m) | 0.13 m | 0.22 m | 0.24 m |
| 콘 recall (≤3 m) | 1.000 | 1.000 | 1.000 |
| 유령 검출 | 0.042 | 0.031 | 0.059 |
| 거짓 GO | 0 | 0 | 0 |
| **판정** | 합격 | 합격 | 합격 |

#### v15 자율주행 1랩 (`20260824_083924_v15_auto_lap`) — **합격**

| 지연 중앙값 | p95 | 방위 오차 | 근거리 콘 recall | 유령 검출 | 거짓 GO |
|---|---|---|---|---|---|
| 35.6 ms | 67.7 ms | 0.71 deg | 1.000 (2123/2123) | 0.059 | 0 |

**유령 검출 0.059 는 v12 `cones_scattered` 와 정확히 같다.** val 에서 v15 의 FP/frame 이
v12 의 두 배로 나왔던 것(학습 runbook §30.4)은 **라벨 규약이 바뀌어 생긴 측정
아티팩트**였다는 뜻이다 — 실제 주행에서는 늘지 않았다. val 은 규약이 달라 비교가
안 되지만, 여기 유령 검출은 **정답 콘이 0 개인 프레임에서 검출이 났는가**라 규약과
무관하다.

주의: **p95 67.7 ms 가 프레임 예산 66.7 ms 를 이미 넘었다.** 시뮬 PC 기준이고 Pi 는
더 느리다.

`green_flag` 이월은 **판정하지 못했다** — 이 세션은 시뮬 렌더 버그(§11) 때문에 신호등을
초록으로 고정해 두어서, 깃발이 이월된 것인지 정상인지 구분할 근거가 없다. 출발선
세션은 **빨강에서 시작**해 빨강 → 초록 전이를 담아야 한다.

### 12.7 테스트

```bash
python3 tools/perception/test_validate_sim.py     # pytest 없이도 돈다
```

부호를 뒤집으면 반드시 불합격이 나오는지까지 15 개로 고정해 뒀다.

> ⚠️ `tools/perception/**/test_*.py` 는 **CI 에서 돌지 않는다.** `colcon test` 는
> `src/` 안만 본다. 파일이 9 개 있는데 자동으로 검사되는 것은 하나도 없다.
> 대회 뒤에 `check.sh` 에 pytest 단계를 넣는 것이 맞다 — 지금 넣으면 실패 하나에
> 팀 전원의 push 가 막힌다(08-23 에 두 번 그랬다).

---

## 13. 콘 출력을 각폭 기반으로 (2026-08-25, 컨테이너 실증)

### 13.1 왜 지면 가정이 이 차에서 특히 나쁜가

카메라가 **0.138 m** 로 아주 낮다. 그래서 지면이 화면에서 빠르게 압축된다:

    2.24 m 앞 지면점의 행 = 139 px,  지평선 = 126 px  ->  **차이 13 px**

검출 박스 아랫변이 알려진 대로 ~7 px 높으면 그것만으로 거리가 2.2 m -> 5.2 m 가 된다.
실제로 `cones_scattered` 한 프레임에서 그렇게 나왔다 (정답 2.236 m):

| | 값 | 오차 |
|---|---|---|
| 각폭 기반 | **1.959 m** | −0.28 m |
| 지면 가정 | 5.151 m | **+2.92 m** |

지면 가정이 원리적으로 틀린 게 아니라 **몇 px 오차에 과민**한 것이다. 정답 박스를
같은 식에 넣으면 2.267 m 로 잘 나온다. 각폭은 그 민감도가 없다.

### 13.2 컨테이너에서 실증한 것 (2026-08-25)

```bash
docker run --rm --cpus=6 -v "$PWD:/workspace" -w /workspace amet-ml:latest bash -lc '
  source /opt/ros/jazzy/setup.bash && source install/setup.bash
  export OMP_WAIT_POLICY=passive
  ros2 run amet_perception detector_node --ros-args --params-file config/sim/detector.yaml \
    -p model_path:=$PWD/models/object_detection/v15_refined/best_ncnn_model \
    -p publish_obstacles:=true -p ncnn_threads:=2 &
  ros2 bag play data/sessions/<세션>/bag --clock --rate 0.25 --topics /camera/image_raw/compressed'
```

세 출력을 같은 stamp 로 교차 검증해 **불일치 0** 이었다:

* `angular_span_rad` 에서 거리를 다시 계산하면 `range_m` 과 일치한다
* 정렬이 `px_height` 내림차순이다
* `PerceptionState` 의 콘 값이 목록 첫 항목과 같다
* `obstacles` 의 (x, y) 가 `range*cos/sin(bearing) + 0.1076` 과 일치한다

> **ultralytics·ncnn 은 두 이미지 어디에도 없다** (`requirements-ml.txt` 가 의도적으로
> 뺐다). 검증할 때는 학습 PC 의 venv 를 `-v .venv-train:/venv` 로 붙이고
> `PYTHONPATH` 에 넣었다. **빌드할 때는 빼야 한다** — venv 의 setuptools 가
> colcon 의 python 빌드를 깨뜨린다(`option --uninstall not recognized`).

지연은 처음에 1187 ms 였는데 `ncnn_threads:=2` 와 `OMP_WAIT_POLICY=passive` 로
**23 ms** 가 됐다. §8 에서 이미 아는 스레드 과다 문제이고, `ros2 run` 으로 직접
띄우면 launch 파일의 환경변수 설정이 빠진다는 것을 노드가 경고로 알려 준다.

### 13.3 남은 것

`detector.launch.py` 에 `publish_obstacles` 인자가 없다. 파라미터 파일로는 들어가지만
런치 인자로 덮어쓰려면 선언이 필요하다 — 실차에서 LiDAR 와 A/B 를 돌릴 때 편하다.

