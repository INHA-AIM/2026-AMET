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
and the LiDAR at x=-0.027 m from `base_link`. Obstacle pass detection derives the
rear-axle threshold as `-wheelbase/2`; obstacle and path coordinates remain in
`base_link`.

## Latched obstacle avoidance

- A centre-path obstacle inside 1.40 m must appear in two distinct LiDAR scans
  before avoidance starts. Re-reading one scan from the faster control timer does
  not increment confirmation.
- The chosen side and target remain latched until the target centre is behind the
  rear axle, its range is increasing, and the target safety circle is at least
  0.05 m outside the 0.27 x 0.195 m vehicle rectangle for two scans.
- The active target is associated by odometry-compensated nearest neighbour within
  0.30 m. A farther cone can be queued but cannot replace the active target before
  the pass condition. A confirmed next cone is handed off without an intermediate
  centre return.
- Candidate transitions sweep the rectangular vehicle footprint along the path at
  at most 0.02 m intervals. If no path on the latched side clears every obstacle,
  the controller stops instead of crossing the active cone.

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

Camera BEV, LiDAR obstacle detection, and planning-control share
`config/system.yaml` and start together. The launch file locates the installed
configuration automatically.

## 1. Run the integrated pipeline safely

```bash
ros2 launch amet_bringup amet.launch.py enable_motion:=false
```

After verifying perception and planned paths, restart with motion enabled.

```bash
ros2 launch amet_bringup amet.launch.py enable_motion:=true
```

## 2. Display the top-down debug view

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
