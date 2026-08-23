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
contains only temporally confirmed traffic-cone tracks derived from one `/scan_filtered` scan.
The source scan uses sensor-data/best-effort QoS.

- `header.stamp` is copied from the source scan and `header.frame_id` is `base_link`.
- Coordinates are metres in the vehicle base frame: +x forward and +y left.
- `id` increases for every new track and is not reused after expiry.
- `confidence` is the confirmation hit ratio clamped to 0.0--1.0.
- `radius` includes the physical cone radius and the planning safety margin.

When `publish_debug_markers` is true, `/lidar/debug_markers` publishes
`visualization_msgs/msg/MarkerArray` for RViz tuning. Blue points are all range clusters,
yellow points passed the width filter, orange spheres are estimated object centres, translucent
yellow/red circles are pending/confirmed safety areas, and text shows width, ID, hit and miss counts.
This is a diagnostic topic, not a planning contract, and can be disabled on the vehicle.
Markers expire after `debug_marker_lifetime_sec`; tracks with a nonzero miss count are hidden by
default. Set `debug_show_stale_tracks` to true only when diagnosing timeout behavior.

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

`/amet/perception/planning_lane` uses
`amet_msgs/msg/PlanningLaneResult`. Its path is ordered near-to-far in the
vehicle base frame, where +x is forward and +y is left.

`/cmd_vel` uses `geometry_msgs/msg/Twist` and has one publisher:
`amet_control`. Control obtains measured longitudinal speed from
`nav_msgs/msg/Odometry` on `/odom`.

## Safety contract

- Motion is disabled unless `enable_motion:=true` is supplied explicitly.
- Stale or invalid lane perception produces a zero official command.
- Missing or stale odometry produces a zero official command.
- Control clamps linear velocity, steering angle, steering rate, and yaw rate
  to profile limits.
