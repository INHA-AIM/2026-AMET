# Architecture

## Design intent

Package boundaries reduce concurrent editing; they do not define permanent team
ownership. Internal nodes and algorithms may change as experiments mature. The
small set of cross-package topics is the stable integration contract.

```text
CompressedImage / LaserScan / Odometry
                 |
                 v
        amet_perception
                 | /amet/perception/state
                 v
          amet_planning
                 | /amet/planning/cmd_vel
                 v
           amet_control
                 | /cmd_vel
                 v
       simulator or vehicle
```

`amet_control` is the only component permitted to publish `/cmd_vel`. It clamps
commands and emits a stop command when its input is stale or motion is disabled.
The initial perception implementation is deliberately a placeholder and reports
invalid output outside the mock profile.

## Profiles

- `mock`: publishes deterministic synthetic sensor messages for integration tests.
- `sim`: connects to simulator topics, with placeholder perception marked invalid.
- `vehicle`: uses the same public topics and algorithms with vehicle parameters.

Profile differences belong in configuration, not forks of algorithm code.
