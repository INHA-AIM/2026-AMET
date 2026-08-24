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

## 거리 산출 방식 재선택 — 지면 가정에서 각폭으로 (2026-08-25)

처음 구현은 박스 아랫변을 지면과 교차시켜 거리를 냈고, 그래서 신뢰 상한이 **2.0 m**
였다. 그 상한은 검출의 한계가 아니라 **방식의 한계**였다.

카메라가 **0.138 m** 로 낮아 지면이 화면에서 빠르게 압축된다 — 2.24 m 앞 지면점은
지평선 아래 **13 px** 다. 검출 박스 아랫변이 몇 px 만 어긋나도 거리가 미터 단위로
튄다. 실제로 한 프레임에서 정답 2.236 m 에 대해 지면 가정이 5.151 m 를 냈다.

각폭 방식은 실루엣 양 끝(접선)이 이루는 각에서 거리를 낸다. 반각이 ``asin(r/d)`` 이므로
``d = r / sin(span/2)`` 다. **콘 중심까지의 거리**라 발밑->중심 보정도 필요 없다.

### 같은 bag, 같은 함수로 두 방식 비교

`project_cone_bbox` 에 `range_mode` 를 두고 v15 예측 박스를 그대로 통과시켜
**base_link 위치 오차**를 쟀다 (중앙값 / p90, m):

| 참 거리 | ground | width |
|---|---|---|
| 0~1.5 m | 0.07 / 0.34 | 0.08 / 0.29 |
| 1.5~2 m | 0.60 / 0.89 | **0.26 / 0.34** |
| 2~3 m | 2.83 / 2.96 | **0.27 / 0.34** |
| 3~4.5 m | 9.09 / 36.94 | **0.47 / 1.06** |

1.5 m 이내는 사실상 무승부고, 그 밖에서는 각폭이 압도적이다.

### 선택

* `camera_obstacle_range_mode: width`
* `camera_obstacle_max_range_m: 3.0` — p90 오차가 반경(0.17 m) 규모를 유지하는
  구간까지만 낸다. 3 m 밖은 오차가 반경을 크게 넘어 충돌 판정에 쓸 수 없고,
  그 구간은 LiDAR (max_valid_range 5.0 m) 몫이다.

`ground` 모드는 파라미터로 남겨 뒀다. 실차에서 두 방식을 다시 비교할 수 있어야 한다.

### 왜 v15 라벨이 있어야 성립하나

v12 라벨은 collision 직육면체라 박스 폭이 실제 콘보다 최대 1.96 배 넓었다. 폭에
스케일 정보가 없었다는 뜻이다. v15 가 원뿔 실루엣으로 바꾸면서 박스 폭이 밑판
0.18 m 와 대응하게 됐고, 그제서야 각폭에서 거리를 낼 수 있게 됐다.

### 남은 검증

위 수치는 **전부 시뮬 bag** 이다. 실차에서는 LiDAR 장애물과 대조하면 절대 정확도를
잴 수 있다 — 두 소스가 같은 콘을 보는 거리 차이가 곧 카메라 위치 오차다.

