# Simulator and vehicle operations

## Prepare a native workspace

Clone this repository beneath the ROS workspace `src` directory, install declared
dependencies, and build with `colcon build --symlink-install`. Keep the supplied
sensor and vehicle drivers unchanged.

The competition entry command sources `/home/physicar/physicar_ws/run.sh`. Place
the repository entry script at that location or use a small forwarding script.
Select behavior through environment variables:

```bash
AMET_PROFILE=sim AMET_ENABLE_MOTION=false \
  source /home/physicar/physicar_ws/run.sh
```

Only set `AMET_ENABLE_MOTION=true` after checking topic mappings, command limits,
stale-input stopping, and the physical emergency-stop procedure.

## Simulator edits

Small changes that have run successfully in the simulator may be committed there,
rebased on `origin/main`, checked, and pushed directly. Preserve unverified or
alternative work on an `exp/*` branch so it cannot break the shared default.

After a simulator validation, tag the exact commit:

```bash
git tag -a sim-ok/YYYYMMDD-N -m "profile, model version, scenario, result"
git push origin sim-ok/YYYYMMDD-N
```

Create `race` from the latest `sim-ok/*` tag only when vehicle integration starts.
Use one designated integrator on site and forward-port every vehicle fix to
`main`. Apply the immutable `competition-final` tag to the submitted commit.

## Repository settings

Configure `main` to allow collaborator pushes while blocking deletion and force
pushes and requiring linear history. Do not require pull requests. CI is a fast
post-push check, so broken `main` must be fixed or reverted before other work.
