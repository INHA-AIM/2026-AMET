# Planning and control runbook

## Coordinate contract

All planning data uses the ROS `base_link` vehicle frame in metres.

- origin: midpoint between the front and rear axles (`base_link` in the official URDF);
- +x: vehicle forward;
- +y: vehicle left;
- -y: vehicle right;
- path points: near to far;
- `/amet/perception/planning_lane`: camera yellow-center reference path;
- `/obstacles`: LiDAR obstacle centres and radii;
- `/amet/planning/debug_markers`: sampled and selected local paths.

The LiDAR detector applies the configured LiDAR x/y/yaw offsets before publishing
`/obstacles` with `header.frame_id=base_link`. The camera BEV also publishes its
metric yellow path in the vehicle frame, so planning compares paths and obstacles
without an additional transform.

The official URDF places the rear axle at x=-0.09 m, the front axle at x=+0.09 m,
and the LiDAR at x=-0.027 m from `base_link`. Pure Pursuit therefore uses
`control_point_offset_m=-0.09` while obstacle and path coordinates remain in
`base_link`.

## Off-track boundary and forced reposition contract

Official Q&A confirmed both of the following competition behaviours.

- The vehicle is not off-track while **at least one wheel remains on the white boundary line**.
- Even a small obstacle collision causes the operator to move the vehicle back to the track centre,
  and the autonomous code must continue working after that move.

The perception road mask therefore includes the complete white boundary line, but never the floor
outside it. The legal four-wheel condition is evaluated by planning/control from road geometry and
wheel positions; it must not be implemented by dilating the learned road label outside the line.
Keep a positive control margin because fence collision carries a separate penalty.

Forced reposition must not require restarting the process or returning to the original start pose.
The runtime contract is:

1. Do not depend on an absolute start position, lap-progress counter or a fixed world pose to produce
   a local path.
2. On a pose discontinuity or input gap, command zero speed and reject stale perception, paths and
   accumulated controller state.
3. Resume from fresh `base_link`-relative perception and obstacle inputs at the new location.
4. Do not unconditionally wait for a new traffic-light transition after mid-run reposition; the race
   state transition policy must distinguish initial start from recovery.

The current relative path and obstacle interfaces already reduce dependence on world odometry, but
the discontinuity detection and state-reset behaviour still require an end-to-end test.

## Sampling and selection

1. Resample the yellow reference path every `path_sample_spacing_m` up to
   `planning_horizon_m`.
2. Generate an odd number of lateral candidates along each reference normal.
   With the current 9 candidates and 0.12 m spacing, offsets are
   `-0.48, -0.36, -0.24, -0.12, 0, +0.12, +0.24, +0.36, +0.48 m`.
3. Apply a fifth-order smooth-step so every candidate starts on the current
   reference and moves smoothly toward its requested offset.
4. For every candidate point and every obstacle, call the team-owned
   `IsCollision()` function. A single collision rejects the complete candidate.
5. Score collision-free candidates using absolute centre offset and accumulated
   heading change. The lowest cost wins. Therefore the zero-offset yellow path
   wins when it is collision-free.
6. If no candidate survives, publish a zero `/cmd_vel` command.

Debug marker colours are yellow=reference, grey=rejected, green=safe candidate and
red=selected path. LiDAR markers and planning markers share `base_link`, so they
can be displayed together in RViz.

## Build

```bash
cd /home/physicar/physicar_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
export ROS_DOMAIN_ID=42
```

Run the following commands in separate terminals after sourcing ROS and the
workspace in every terminal. Replace `sim` with `vehicle` on the real car.

## 1. Hold and verify camera tilt

```bash
ros2 run amet_perception camera_pose_hold \
  --ros-args --params-file config/sim/system.yaml
```

## 2. Run camera yellow-line BEV perception

```bash
python3 -m amet_perception.opencv.bev gui
```

Use `off` instead of `gui` during timed driving to disable visualization load.
The GUI mode serves the camera colour BEV through the PhysiCar MYAPP page.

## 3. Run LiDAR obstacle detection

```bash
ros2 run amet_lidar_perception lidar_obstacle_node \
  --ros-args --params-file config/sim/system.yaml
```

## 4. Run integrated planning and control safely

```bash
ros2 run amet_planning_control control_node \
  --ros-args --params-file config/sim/system.yaml \
  -p enable_motion:=false
```

Verify inputs first, then restart only the final command with
`-p enable_motion:=true` to permit motion.

## 5. Display the top-down debug view

```bash
rviz2
```

Set Fixed Frame to `base_link` and add two `MarkerArray` displays:

- `/lidar/debug_markers`
- `/amet/planning/debug_markers`

Useful checks:

```bash
ros2 topic echo /amet/perception/planning_lane --once
ros2 topic echo /obstacles --once
ros2 topic hz /amet/planning/debug_markers
ros2 topic echo /cmd_vel
```
