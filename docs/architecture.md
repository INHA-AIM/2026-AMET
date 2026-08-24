# Architecture

## Design intent

Package boundaries reduce concurrent editing; they do not define permanent team
ownership. Internal nodes and algorithms may change as experiments mature. The
small set of cross-package topics is the stable integration contract.

```text
CompressedImage --------> amet_perception
                                |
                                | /amet/perception/planning_lane
                                | PlanningLaneResult (grid/metadata)
PoseStamped (map) --------------|
route.json (map) ---------------|
Odometry ---------------------->|
Obstacles (/obstacles) -------->|
                                v
            amet_planning_control (planning + control)
                                | /cmd_vel
                                v
                      simulator or vehicle
```

`amet_planning_control` is the only component permitted to publish `/cmd_vel`. In
simulator mode it projects `vehicle_pose` onto the closed `route.json` centreline,
transforms a forward slice to the vehicle frame, and samples collision-free local paths,
then tracks the selected in-memory path with Advanced Stanley control. It
emits a stop command when lane, pose, obstacle, or odometry input is stale or invalid,
when no safe path exists, or when motion is disabled.
The initial perception implementation is deliberately a placeholder and reports
invalid output outside the mock profile.

## Profiles

- `mock`: publishes deterministic synthetic sensor messages for integration tests.
- `sim`: connects to simulator topics, with placeholder perception marked invalid.
- `vehicle`: uses the same public topics and algorithms with vehicle parameters.

Profile differences belong in configuration, not forks of algorithm code.
