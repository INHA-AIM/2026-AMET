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
