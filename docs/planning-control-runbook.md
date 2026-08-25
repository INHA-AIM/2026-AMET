# Planning and control runbook

## Coordinate and message contract

All planning data uses the ROS `base_link` vehicle frame in metres.

- origin: vehicle `base_link`;
- +x: vehicle forward;
- +y: vehicle left;
- -y: vehicle right;
- path points: ordered near to far;
- `/amet/perception/planning_lane`: perception `PlanningLaneResult`;
- `/obstacles`: LiDAR obstacle centres and radii;
- `/odom`: measured vehicle speed;
- `/amet/planning/debug_markers`: reference, candidates, selected path, LD target and mode.

`PlanningLaneResult.path` is the only driving reference. Planning/control does not
require `route.json`, a map pose, or the simulator truth publisher. The message's
drivable grid and path come from the same camera frame and therefore share one
vehicle coordinate system with the LiDAR obstacles.

The official URDF places the rear axle at x=-0.09 m, the front axle at x=+0.09 m,
and the LiDAR at x=-0.027 m from `base_link`. Advanced Stanley uses the configured
`control_point_offset_m` while obstacle and path coordinates remain in `base_link`.

## Reference and local-path selection

1. Receive a fresh, valid `PlanningLaneResult` with at least two centreline points.
2. Classify the upcoming path shape over `driving_mode_selection.preview_distance_m`.
3. Without an active obstacle, follow the perception centreline directly.
4. When LiDAR intersects the short reference or extended candidate preview, resample
   the perception centreline every `local_planner.path_sample_spacing_m`.
5. Generate an odd number of lateral candidates along the sampled reference normals.
6. Apply the GT smooth-step lateral transition, drivable-area cost, collision cost,
   long-preview cost spreading, and confirmed cost-margin path switching.
7. Track the selected in-memory path with the GT mode-specific Advanced Stanley
   parameters and publish `/cmd_vel`.

The local planner never samples from a simulator global route on `main`; it always
starts from the current perception message path.

## Safety and recovery

The node publishes a zero command when any required input is stale, the perception
path is invalid, planning cannot produce a path, control input is invalid, or motion
is disabled. Because all reference data is relative to the current camera frame,
forced reposition does not depend on a stored world pose or lap index. A fresh valid
lane, obstacle message, and odometry sample are sufficient to resume.

## Debug markers

Set the RViz fixed frame to `base_link` and display:

- `/lidar/debug_markers`;
- `/amet/planning/debug_markers`.

Planning markers include:

- `01_reference_perception`: perception centreline;
- long preview and rejected/safe local candidates;
- selected path;
- actual LD waypoint;
- active driving-mode text.

## Build and run

```bash
cd /home/physicar/physicar_ws/2026-AMET
source /opt/ros/jazzy/setup.bash
./run.sh
```

`run.sh` rebuilds and starts camera perception, LiDAR perception, and integrated
planning/control. It does not start `sim_truth_publisher`.

Useful checks:

```bash
ros2 topic echo /amet/perception/planning_lane --once
ros2 topic hz /amet/perception/planning_lane
ros2 topic echo /obstacles --once
ros2 topic hz /amet/planning/debug_markers
ros2 topic echo /cmd_vel
```
