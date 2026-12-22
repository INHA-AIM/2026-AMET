# Architecture

## Design intent

Package boundaries reduce concurrent editing; they do not define permanent team
ownership. Internal nodes and algorithms may change as experiments mature. The
small set of cross-package topics is the stable integration contract.

```text
CompressedImage --------> amet_perception
                                |
                                | /amet/perception/planning_lane
                                | PlanningLaneResult (vehicle frame)
Odometry ---------------------->|
Obstacles (/obstacles) -------->|
                                v
            amet_planning_control (planning + control)
                                | /cmd_vel
                                v
                      simulator or vehicle
```

`amet_planning_control` is the only component permitted to publish `/cmd_vel`. The same
node samples collision-free local paths from the vehicle-frame reference lane,
then tracks the selected in-memory path with Pure Pursuit plus lateral PD. It
emits a stop command when lane, obstacle, or odometry input is stale or invalid,
when no safe path exists, or when motion is disabled.
The initial perception implementation is deliberately a placeholder and reports
invalid output outside the mock profile.

## Profiles

- `mock`: publishes deterministic synthetic sensor messages for integration tests.
- `sim`: connects to simulator topics, with placeholder perception marked invalid.
- `vehicle`: uses the same public topics and algorithms with vehicle parameters.

Profile differences belong in configuration, not forks of algorithm code.
