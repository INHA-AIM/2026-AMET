# ROS interfaces

## Official inputs

| Topic | Type | Consumer | QoS |
|---|---|---|---|
| `/camera/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` | perception | sensor data |
| `/scan` | `sensor_msgs/msg/LaserScan` | perception | sensor data / best effort |
| `/scan_filtered` | `sensor_msgs/msg/LaserScan` | perception | sensor data / best effort |
| `/odom` | `nav_msgs/msg/Odometry` | perception/planning adapters | reliable |
| `/imu` | `sensor_msgs/msg/Imu` | future adapter | sensor data |
| `/battery_state` | `sensor_msgs/msg/BatteryState` | future health monitor | reliable |

## Lidar obstacle contract

`/obstacles` uses `amet_msgs/msg/ObstacleArray` with reliable keep-last-10 QoS. Each message
contains the small-obstacle candidates detected in that single `/scan_filtered` scan, after a
brief hold. The detector is not a tracker: it assigns no ID and never re-identifies an obstacle
across frames — matching is a one-shot nearest-position lookup used only to decide whether to
reset or extend a hold, not an identity. A new detection appears immediately, with no confirmation
delay; only disappearance is delayed. An obstacle absent from the current scan is still published,
at its last known position, until it has been missing for more than `hold_frames` consecutive
scans (default 3), at which point it is dropped. The source scan uses sensor-data/best-effort QoS.

- `header.stamp` is copied from the source scan and `header.frame_id` is `base_link`.
- Coordinates are metres in the vehicle base frame: +x forward and +y left.
- `radius` includes the physical cone radius and the planning safety margin.
- `max_obstacle_center_range` limits the final estimated centre distance independently of the
  raw surface-point limit `max_valid_range`.
- `hold_match_distance` (default 0.30 m) is how close a new detection must be to a held obstacle's
  last position to refresh it instead of miss-counting it; `hold_frames` (default 3) is how many
  consecutive scans a held obstacle may go undetected before it is dropped.

When `publish_debug_markers` is true, `/lidar/debug_markers` publishes
`visualization_msgs/msg/MarkerArray` for RViz tuning. Blue points are all range clusters,
yellow points passed the point-count, width and centre-range filters, orange spheres are the held
object centres actually published on `/obstacles` (so a held-but-currently-undetected obstacle
still shows here), red circles are the safety areas, and text shows point count and width. The
cyan circle shows `max_obstacle_center_range`; yellow and red detections appear only inside it.
This is a diagnostic topic, not a planning contract, and can be disabled on the vehicle.
Markers expire after `debug_marker_lifetime_sec`, so old scans cannot accumulate in RViz.

## Internal contract

`/amet/perception/state` uses `amet_msgs/msg/PerceptionState`. The v0 message
contains:

- source timestamp and overall validity;
- road lateral and heading errors;
- cone detection, bearing, range, and confidence;
- traffic state, confidence, and confirmation flag.

Unknown perception values are governed by the validity/detection fields. Model
tensors, segmentation masks, and framework-specific outputs must remain private
to the perception package.

### Camera detector topics

`amet_perception/detector_node` fills the `cone_*` and `traffic_*` fields of
`PerceptionState`. It does **not** touch `road_*` — that belongs to the OpenCV
BEV path.

| Topic | Type | Contract |
|---|---|---|
| `/amet_detector/camera_obstacles` | `amet_msgs/msg/ObstacleArray` | **Shadow obstacle contract.** All control-eligible cone detections in `base_link` coordinates (+x forward, +y left). This is intentionally separate from the live LiDAR `/obstacles` topic and is not consumed by planning yet. |
| `/amet_detector/camera_obstacle_diag` | `std_msgs/msg/String` (JSON) | Diagnostic companion with source, output range limit, per-object bearing/range/confidence and hold state. Not a planning contract. |
| `/traffic_light/green_flag` | `std_msgs/Bool` | **Latched start signal.** Latency-insensitive: `TRANSIENT_LOCAL`, so a late subscriber still receives it. Goes `true` once and never returns to `false`. The same topic name is used by `opencv/traffic_light.py`, so consumers do not care which node runs. **The latch only clears when the detector process restarts** — see the warning below. |
| `/amet_detector/traffic_diag` | `std_msgs/String` (JSON) | Diagnostic only. Box height, estimated range, lit-pixel count, per-colour ratios, and the reason a state is `UNKNOWN`. Used to retune thresholds on the vehicle. |
| `/amet_detector/latency` | `std_msgs/String` (JSON) | Diagnostic only. `processed_fps` is the trustworthy figure; `dropped_in_callback` under-reports because `sensor_data` QoS discards inside the middleware. |
| `/amet_detector/debug/compressed` | `sensor_msgs/CompressedImage` | Diagnostic only. Draws **every** detection with size and range so the usable range can be read off the image. |

#### Camera obstacle shadow contract

The camera obstacle topic reuses the LiDAR `ObstacleArray` geometry so a later
source selector or fusion adapter can feed planning without changing its message
type. It does **not** publish to or remap `/obstacles` in the current phase.

- `header.stamp` is copied from the source camera frame and `frame_id` is `base_link`.
- Every accepted cone is published, ordered near-to-far; this is not limited to the
  single largest cone in `PerceptionState`.
- `x`, `y` are the estimated cone centre in metres. `radius=0.17 m` is the same
  planning safety radius currently used by LiDAR.
- New detections need two consecutive frames. A confirmed detection is held for
  one missing frame. This is short dropout filtering, not object identity tracking.
- The bag-verified control range is **up to 1.5 m**. Detections from 1.5 to 2.0 m
  are best-effort early information; nothing beyond 2.0 m is published.
- Bearing and radial distance are available as `atan2(y, x)` and `hypot(x, y)`.
  Consumers should prefer Cartesian values because the collision checker already
  uses that frame and the array supports multiple obstacles.

The isolated bag procedure and measured v15 result are in
[`perception-camera-obstacle-validation.md`](./perception-camera-obstacle-validation.md).

#### `cone_range_m` is only trustworthy within 3 m

The range comes from the ground-plane assumption (the box bottom touches the
ground), not from a depth sensor. That assumption degrades with distance: the
error is ~0.13 m at 1.5 m and grows to **tens of metres beyond 5 m**, because a
single pixel of bottom-edge error maps to metres near the horizon. It is a
structural limit of the method, not a model defect — a better detector does not
fix it.

**Planning must not use `cone_range_m` beyond 3 m.** Use `cone_detected` and
`cone_bearing_rad` for anything further out; bearing stays accurate (median
0.71 deg over a full autonomous lap) because it is a horizontal quantity and does
not depend on the ground plane. For range beyond 3 m, LiDAR is the right source.

#### The start latch survives a run — restart the detector between runs

`green_flag` is `TRANSIENT_LOCAL`, so a subscriber that connects late receives
the last sample immediately. If the detector is **not** restarted between runs
and it saw green in the previous run, that stale `true` is what the new
subscriber gets — the planner starts on a red light, which is a 10 s penalty.

Observed in `20260823_210216_light_sweep`: ground truth was RED for the whole
111 s recording, yet `green_flag` carried exactly one `true` at t=0.

Either restart the detector for every run, or clear the latch explicitly:

```bash
ros2 topic pub --once /amet_detector/reset_green_flag std_msgs/msg/Empty {}
```

`tools/perception/validate_sim.py` checks this, but only when the recording
starts with the light **red** — a session that begins green cannot distinguish a
carried-over latch from a legitimate one.

`traffic_confirmed` is deliberately conservative — it requires a minimum box
size for colour (25 px) and for confirmation (30 px) plus three consecutive
consistent frames. A false GO costs 10 seconds; withholding confirmation only
makes planning wait.

`/amet/perception/planning_lane` uses
`amet_msgs/msg/PlanningLaneResult`. Its path is ordered near-to-far in the
vehicle base frame, where +x is forward and +y is left.

`/cmd_vel` uses `geometry_msgs/msg/Twist` and has one publisher:
`amet_planning_control`. Control obtains measured longitudinal speed from
`nav_msgs/msg/Odometry` on `/odom`.

## Safety contract

- Motion is disabled unless `enable_motion:=true` is supplied explicitly.
- Stale or invalid lane perception produces a zero official command.
- Missing or stale odometry produces a zero official command.
- Control clamps linear velocity, steering angle, steering rate, and yaw rate
  to profile limits.
