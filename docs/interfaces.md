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
- `radius=0.14 m` is the collision envelope around the cone centre (the circumscribed
  circle of the 20 cm square base). It does **not** include vehicle size or planning
  margin. Planning separately adds the official vehicle half-width `0.0975 m` and
  `obstacle_clearance_margin_m=0.03 m`, so each quantity is counted exactly once.
- `physical_cone_radius=0.06 m` is used only to recover the centre from the LiDAR
  surface return. It is not added again during collision checking.
- `max_obstacle_center_range` limits the final estimated centre distance independently of the
  raw surface-point limit `max_valid_range`.
- `hold_match_distance` (default 0.30 m) is how close a new detection must be to a held obstacle's
  last position to refresh it instead of miss-counting it; `hold_frames` (vehicle default 1) is how many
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
| `/amet_detector/obstacles` | `amet_msgs/ObstacleArray` | **Off by default** (`publish_obstacles`). An adapter for A/B testing against LiDAR on the vehicle: same type the LiDAR node publishes on `/obstacles`, so planning switches sources with its `obstacle_topic` parameter and no code change. `radius` here is a **class constant** (a cone is 0.18 m wide), not a measurement — unlike LiDAR, which measures cluster width and filters on it. Prefer `cone_bearings` when writing new consumers. |
| `/amet_detector/cone_bearings` | `std_msgs/String` (JSON) | **The camera cone contract.** Per cone: `bearing_rad`, `angular_span_rad` (the blocked angular sector, not a point), `range_m`, `range_m_ground`, `px_height`, `conf`, `range_valid`. Nearest first, by box height. Carries only what is measured — there is no invented radius here. |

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

#### `cone_range_m` comes from the box **width**, and is good to about 6 m

A cone is rotationally symmetric, so its silhouette width is always its base
diameter (0.18 m) no matter the viewing angle. The two silhouette edges are
tangents, so the subtended half-angle is `asin(r / d)` and the range follows as
`d = r / sin(span / 2)`. This is a **radial** distance and decomposes as
`x = d * cos(bearing)`, `y = d * sin(bearing)`.

Measured on a full autonomous lap (absolute error, median / p90, in metres):

| range | ground-plane | box height | **box width** |
|---|---|---|---|
| 0–1.5 m | 0.13 / 0.38 | 0.20 / 0.26 | 0.20 / 0.27 |
| 1.5–3 m | 2.13 / 6.56 | 0.35 / 0.41 | **0.32 / 0.39** |
| 3–4.5 m | 9.57 / 37.04 | 0.49 / 1.27 | **0.33 / 0.45** |
| 4.5–6 m | 10.71 / 31.22 | 1.07 / 1.56 | **0.18 / 0.47** |

The older ground-plane estimate (box bottom touches the ground) is still
published as `range_m_ground` for comparison, but it is not what `cone_range_m`
carries any more: it diverges past 3 m because the bottom edge approaches the
horizon, where one pixel is worth metres.

This only became possible with the v15 labels. Under v12 the boxes came from the
collision cuboid and were up to 1.96x wider than the cone, so width carried no
usable scale.

Bearing is the most reliable output at any distance — median 0.71 deg over a
full lap, and still 0.4 deg in the 3–6 m band. Width-based range is also
insensitive to camera pitch, because a horizontal angle barely moves when the
camera nods.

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

The message keeps its historical field names so recorded bags remain readable.
At the perception/planning boundary they map to canonical roles as follows:
`white_left=left_track_boundary`, `white_line1=left_lane_center`,
`path/white_center=track_center`, `white_line2=right_lane_center`, and
`white_right=right_track_boundary`. Normal planning selects only the three centre
paths. The outer boundaries define the road envelope; a vehicle-centre emergency
limit is generated `vehicle_half_width_m + road_edge_margin_m` inside them.
These five perception paths describe the observed track in `base_link`; their
common centre curve is therefore allowed to start laterally offset from the
vehicle. Road-edge observations are shifted inward along their local normals,
and a gated yellow-centre observation is fused with equal source weight. The
perception curve must never be snapped to `(0,0)`, because that would erase the
cross-track error whenever the car is not centred. The downstream 21-point
conditioner, by contrast, deliberately starts its driveable joining trajectory
at the current vehicle pose `(0,0)` and heading zero.

`/cmd_vel` uses `geometry_msgs/msg/Twist` and has one publisher:
`amet_planning_control`. Control obtains measured longitudinal speed from
`nav_msgs/msg/Odometry` on `/odom`.

`controller_mode=pure_pursuit|stanley` selects the sole `/cmd_vel` tracking
algorithm and defaults to `pure_pursuit`. Path selection, avoidance latch,
curvature speed planning, and actuator limits are common. Stanley remains a
rollback mode; the former PP shadow topic was removed after PP became active so
the race profile no longer calculates the same controller twice. After the
start gate opens, invalid/stale input uses the held-steering recovery creep.

If a current 5-line role still has at least two finite forward points but the
21-point conditioner failed only because the input count/horizon was too short,
recovery aims `five_line_recovery_lookahead_m` ahead on that sparse role and
blends its Pure-Pursuit steering into the previous steering by
`five_line_recovery_blend_ratio`. Curvature, self-intersection, envelope, and
obstacle rejection never use this bypass. During an avoidance latch only the
held left/right lane role is eligible; an emergency-limit role keeps the prior
steering. The blended result uses the same steering-angle, steering-rate, and
yaw-rate clamps as normal Stanley/Pure-Pursuit tracking.

Before lane selection, the integrated planner optionally fills only an invalid
path or a path shorter than `path_memory_minimum_horizon_m` from odometry-carried
history. A valid current corridor that jumps by more than the odom-compensated
distance/heading gate is replaced atomically by all five remembered paths until
two distinct new frames agree; a rejected jump cannot overwrite memory. History
expires after `path_memory_sec` and is cleared on odometry discontinuity. The
resulting centre candidates are then
fit to 21-point vehicle-anchored cubic Bezier paths. A fitted path is accepted
only when its curvature is below the steering limit minus
`path_steering_margin_deg`. The road envelope rejects only a path whose oriented
vehicle cross-section no longer overlaps the measured track by
`minimum_track_overlap_m`; it does not require the full body to remain inside.
Cross-sections are selected by spatial projection onto the paired six-point
boundaries rather than by array index. Obstacle clearance is evaluated on these
conditioned paths, not on the original sparse polyline. A separately stored last
feasible 21-point path may be odom-carried and reconditioned for at most
`feasible_path_memory_sec`, but only after current boundary and obstacle checks;
an active avoidance latch also requires the same held lane role.
Normal avoidance activation still requires a LiDAR obstacle supported by the
road boundary or drivable grid for two scans. Once the latch is active, however,
all valid LiDAR obstacles in the local planning horizon participate in swept
path collision checks. Thus a temporary BEV/6-point road disagreement cannot
permit an early centre return across an obstacle; this conservative expansion
does not make off-track objects trigger a new avoidance latch during normal driving.
Avoidance completion deliberately has no cone-ID tracker, range-trend
hysteresis, or next-cone queue. It stores only the initially blocked left/right
side and the longitudinal distance remaining until that cone passes the rear
axle (plus 0.05 m). Same-side LiDAR observations may reduce this scalar and
odometry travel reduces it while the cone is outside the side field of view; a
farther same-side cone can never increase it. Two completed scans debounce the
release. At completion, the centre-return curve is swept against all current
LiDAR obstacles. If it is blocked by the next slalom cone, the safest left/right
role is selected directly from that same scan; otherwise the vehicle returns to
the track centre.

When avoidance is inactive and the selected role is the track centre, the
optional corner-inside stage estimates robust signed curvature from the
conditioned 21-point path. Positive curvature blends toward the left-lane centre
and negative curvature toward the right-lane centre. A spatial smoothstep makes
the path centre→inside→centre; `corner_inside_ratio=1` never exceeds the inside
lane centre. The largest requested ratio is tried first and reduced in 0.1 steps
until the vehicle-anchored cubic path passes curvature, envelope,
self-intersection, and swept-LiDAR collision checks. Any active obstacle
avoidance latch bypasses this shortcut entirely.

The selected 21-point path also feeds one controller-independent forward speed
planner.  It median-filters discrete curvature, uses the preview-window p90
rather than a single maximum, and applies separate corner-entry/exit thresholds
with distinct-frame confirmation.  The curve limit is
`sqrt(planned_lateral_acceleration_mps2 / abs(curvature))`; the approach limit
adds the configured maximum-deceleration envelope.  This same longitudinal
limit is passed identically to active Adaptive Pure Pursuit and rollback
Advanced Stanley. Each controller still applies the common acceleration/deceleration
limits and the loose output-steering safety clamp, so the shared plan does not
remove final actuator protection.

## Safety contract

- Motion is disabled only when `enable_motion:=false` is selected or the start
  gate has not opened.
- After the start gate opens, stale/invalid lane, obstacle, odometry, or planning
  input produces the configured held-steering recovery creep instead of an
  indefinite zero-speed command.
- Control clamps linear velocity, steering angle, steering rate, and yaw rate
  to profile limits.
