# v15 camera obstacle shadow validation

## Decision

Passing only one cone's angle and distance is too narrow for obstacle avoidance.
The detector now additionally publishes all control-eligible cones as
`amet_msgs/msg/ObstacleArray` on `/amet_detector/camera_obstacles`:

- frame: `base_link`, +x forward and +y left;
- position: cone centre `(x, y)` in metres;
- radius: `0.17 m`, aligned with the current LiDAR planning contract;
- source time: copied from the camera frame;
- ordering: near-to-far, no persistent object ID.

This lets a later selector/fusion node consume camera and LiDAR in the same
geometry. The live LiDAR topic `/obstacles`, integrated launch, and planning input
were **not changed**. The camera topic remains shadow-only until real-vehicle and
sim integration are explicitly approved.

`/amet_detector/camera_obstacle_diag` preserves the values useful for tuning:
bearing, range, confidence, rejected-reason counts and whether an output is held.
The planning message intentionally stays framework-independent.

## Robustness policy

The bottom-centre of each cone bbox is intersected with the ground, then the
physical cone radius is added to estimate its centre in `base_link`. All cones are
processed; `/amet/perception/state` keeps its existing single-cone behaviour.

- Two consecutive detections confirm a new obstacle, suppressing one-frame FP.
- One missing frame is held, preventing a single model dropout from clearing it.
- Up to **1.5 m** is the bag-verified control range.
- 1.5--2.0 m is best-effort early information.
- Beyond 2.0 m is rejected because monocular ground intersection becomes unstable.
  LiDAR remains the preferred distance source there.

This split is deliberate: camera bearing remains useful farther away, but a
planner-facing Cartesian obstacle must use the stricter range contract.

## Isolated bag procedure

Use a ROS domain not used by the live stack. Record only the new outputs:

```bash
ROS_DOMAIN_ID=77 ros2 launch amet_bringup detector.launch.py profile:=sim \
  model_path:=$PWD/models/object_detection/v15_refined/best_ncnn_model \
  ncnn_threads:=4 debug_image:=false

ROS_DOMAIN_ID=77 ros2 bag record -o /tmp/camera_obstacles \
  /amet_detector/camera_obstacles \
  /amet_detector/camera_obstacle_diag </dev/null

ROS_DOMAIN_ID=77 ros2 bag play \
  data/sessions/20260823_213506_cones_scattered/bag --clock </dev/null

python3 tools/perception/validate_camera_obstacles.py \
  data/sessions/20260823_213506_cones_scattered/bag \
  /tmp/camera_obstacles
```

The validator uses the source bag's simulator object poses, interpolated vehicle
pose and measured camera tilt. A partially visible cone counts as visible when
its projected bbox intersects the image; requiring its centre inside the image
incorrectly labels real edge detections as false positives.

## Final result (2026-08-25)

Input: `20260823_213506_cones_scattered`, full 98 s session, v15 NCNN,
`ncnn_threads=4`.

| Check | Result | Gate |
|---|---:|---:|
| Message contract errors | 0 | 0 |
| Output rate | 15.15 Hz | >=13 Hz |
| Precision | 0.958 (385/402) | >=0.90 |
| Recall, <=1.5 m | 0.942 (371/394) | >=0.94 |
| Position error, median | 0.062 m | <=0.35 m |
| Position error, p95 | 0.349 m | <=0.80 m |
| Bearing error, median | 2.43 deg | <=5 deg |

The 1.5--2.0 m bin recalled only 14/114 (0.123), confirming it must not be a
safety gate. The final replay artifact is under
`/tmp/amet-camera-obstacles-final.9tnVfN/output` on the validation host; it is a
temporary bag and is not tracked by Git.

## Not done in this phase

- no remap or publication to `/obstacles`;
- no camera/LiDAR fusion or source selector;
- no planning-control subscription change;
- no integrated simulator run;
- no real-vehicle tuning.

The next integration step should be a separate selector/fusion node that watches
freshness of both sources and prefers LiDAR when healthy. It should fall back to
camera only within the verified range, rather than allowing two publishers on
`/obstacles`.

---

## 거리 산출 방식 재선택 — 세 가지를 재고 hybrid 로 (2026-08-25)

처음 구현은 박스 아랫변을 지면과 교차시켜 거리를 냈고, 그래서 신뢰 상한이 **2.0 m**
였다. 그 상한은 검출의 한계가 아니라 **방식의 한계**였다.

카메라가 **0.138 m** 로 낮아 지면이 화면에서 빠르게 압축된다 — 2.24 m 앞 지면점은
지평선 아래 **13 px** 다. 박스 아랫변이 몇 px 만 어긋나도 거리가 미터 단위로 튄다.

각폭 방식은 실루엣 양 끝(접선)이 이루는 각에서 거리를 낸다. 반각이 ``asin(r/d)`` 이므로
``d = r / sin(span/2)`` 다. **콘 중심까지의 거리**라 발밑->중심 보정이 필요 없다.

### 시뮬에서 눈으로 먼저 본다

```bash
./tools/perception/watch_camera_obstacles.sh            # hybrid, 3 m
./tools/perception/watch_camera_obstacles.sh ground 2.0 # 같은 장면을 다른 모드로
```

**기존 `/obstacles` 와 판제에는 손대지 않는다.** 확인할 것:

* `obstacles` 가 **가까운 순**인가
* 콘이 왼쪽에 있을 때 `y` 가 **양수**인가 — 부호가 뒤집히면 회피가 반대로 간다
* 콘이 없을 때 목록이 비는가
* `camera_obstacle_diag` 의 `rejected` 사유가 납득되는가

### 같은 bag·같은 검증기·같은 3 m 상한으로 셋을 비교

```bash
# 각 모드마다 한 번씩. --max-range 는 노드 설정과 **같아야 한다**
ros2 run amet_perception detector_node --ros-args --params-file config/sim/detector.yaml \
    -p model_path:=$PWD/models/object_detection/v15_refined/best_ncnn_model \
    -p camera_obstacle_range_mode:=hybrid -p camera_obstacle_max_range_m:=3.0 &
timeout -s INT 45 ros2 bag record -o /tmp/out \
    /amet_detector/camera_obstacles /amet_detector/camera_obstacle_diag
python3 tools/perception/validate_camera_obstacles.py <세션>/bag /tmp/out --max-range 3.0
```

| 항목 | ground | width | **hybrid** |
|---|---|---|---|
| precision | 0.914 | **0.960** | 0.943 |
| recall <=1.5 m | **0.948** | 0.918 | **0.948** |
| 위치 오차 중앙값 | **0.081 m** | 0.216 m | 0.202 m |
| 위치 오차 p95 | 0.619 m | 0.551 m | **0.533 m** |
| 방위 오차 | 2.37 deg | 1.79 deg | **1.75 deg** |
| recall 1.5~2.0 m | 0.784 | 0.982 | **1.000** |
| recall 2.0~2.5 m | 0.125 | 0.966 | **0.985** |
| recall 2.5~3.0 m | **0.000** | 0.860 | 0.852 |
| 판정 | 합격 | **불합격** | **합격** |

### width 단독이 왜 근거리에서 졌나

**1 m 이내 검출 박스의 60% 가 화면 좌우에 잘린다**(1~2 m 구간은 0%). 잘리면 각폭이
실제보다 좁아지고 거리가 멀게 나온다. 그래서 근거리 recall 이 0.918 로 게이트(0.94)를
못 넘었다.

오프라인 비교(정답과 짝지어진 검출만 본 것)에서는 이 손실이 안 보였다 — **A/B 를
돌려야 나오는 종류의 문제였다.**

### hybrid — 실패 조건을 직접 본다

거리 추정치로 구간을 나누면 경계에서 값이 튀고, 그 추정치 자체가 못 미더울 때는
기준으로 쓸 수 없다. 대신 **박스가 화면 경계에 닿았는지**를 본다. 그것이 각폭이
깨지는 조건 그 자체다.

    camera_obstacle_range_mode: hybrid       # 잘리면 ground, 아니면 width
    camera_obstacle_max_range_m: 3.0

``ground`` 와 ``width`` 도 파라미터로 남겨 뒀다. 실차에서 셋을 다시 비교할 수 있어야 한다.

### 왜 v15 라벨이 있어야 성립하나

v12 라벨은 collision 직육면체라 박스 폭이 실제 콘보다 최대 1.96 배 넓었다. 폭에
스케일 정보가 없었다는 뜻이다. v15 가 원뿔 실루엣으로 바꾸면서 박스 폭이 밑판
0.18 m 와 대응하게 됐고, 그제서야 각폭에서 거리를 낼 수 있게 됐다.

### 남은 검증

위 수치는 **전부 시뮬 bag** 이다. 실차에서는 LiDAR 장애물과 대조하면 절대 정확도를
잴 수 있다 — 두 소스가 같은 콘을 보는 거리 차이가 곧 카메라 위치 오차다.
