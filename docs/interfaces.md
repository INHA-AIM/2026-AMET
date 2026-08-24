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
| `/traffic_light/green_flag` | `std_msgs/Bool` | **Latched start signal.** Latency-insensitive: `TRANSIENT_LOCAL`, so a late subscriber still receives it. Goes `true` once and never returns to `false`. The same topic name is used by `opencv/traffic_light.py`, so consumers do not care which node runs. **The latch only clears when the detector process restarts** — see the warning below. |
| `/amet_detector/traffic_diag` | `std_msgs/String` (JSON) | Diagnostic only. Box height, estimated range, lit-pixel count, per-colour ratios, and the reason a state is `UNKNOWN`. Used to retune thresholds on the vehicle. |
| `/amet_detector/latency` | `std_msgs/String` (JSON) | Diagnostic only. `processed_fps` is the trustworthy figure; `dropped_in_callback` under-reports because `sensor_data` QoS discards inside the middleware. |
| `/amet_detector/debug/compressed` | `sensor_msgs/CompressedImage` | Diagnostic only. Draws **every** detection with size and range so the usable range can be read off the image. |
| `/amet_detector/obstacles` | `amet_msgs/ObstacleArray` | **Camera cones as obstacles**, `base_link`, nearest first. Same type the LiDAR node publishes on `/obstacles`, so planning can switch sources by changing its `obstacle_topic` parameter — no code change. Only cones within `obstacle_max_range_m` (3 m) appear; beyond that the position is not trustworthy, so it is omitted rather than sent with a wide radius. |
| `/amet_detector/cone_bearings` | `std_msgs/String` (JSON) | **For fusion.** Every cone with bearing, box height, confidence, range and a `range_valid` flag — **no distance cut**. Bearing stays accurate to about 6 m (0.4 deg at 3–6 m) while range collapses past 3 m, so this is what labels a LiDAR cluster "cone" at a distance the obstacle topic cannot cover. |

#### Two sources of cone obstacles, deliberately

`/obstacles` (LiDAR) and `/amet_detector/obstacles` (camera) carry the same type
and the same frame. This is redundancy, not duplication: which one behaves
better on the real vehicle is not known yet, and planning can swap between them
with a launch argument. They are **not** merged automatically — nothing
subscribes to the camera topic by default.

The two are good at different things. LiDAR measures range directly and reaches
5 m. The camera knows *what* an object is, and its bearing stays accurate to
about 6 m, but its range comes from the ground-plane assumption and collapses
past 3 m. A fusion node that labels LiDAR clusters using
`/amet_detector/cone_bearings` is the obvious next step; it is deliberately left
until real-vehicle data exists, because its association thresholds cannot be set
from simulation.

#### `cone_range_m` is a forward distance, not a radial one

The range comes from the ground-plane assumption (the box bottom touches the
ground), not from a depth sensor. It is measured **along the vehicle x axis**:
recovering a position as `x = range * cos(bearing)` shortens x by 16 % at a
bearing of 33 deg. Use `amet_perception.cone_geometry.ground_point`, which
intersects the full ray with the ground and returns `(x, y)` directly. That assumption degrades with distance: the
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
