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

## Organizer-provided Codespace policy

The organizer-provided Codespace is a deployment and validation environment, not
a development workspace. Do not edit team source files or run `git pull`,
`git push`, `git commit`, merge, or rebase there.

All changes must be implemented, reviewed, tested, committed, and pushed from a
team member's local development environment. A designated integrator then uploads
a snapshot of the exact validated commit to the Codespace, builds it, and records
the commit SHA, profile, model version, and scenario with the test result.

If a problem is discovered in the Codespace, reproduce and fix it locally first.
Upload a new commit snapshot after local checks pass; do not preserve an emergency
edit that exists only in the Codespace.

This policy prevents ephemeral simulator edits and an unknown remote state from
becoming the team's unofficial source of truth. `main` remains the only shared
development source of truth.

## Simulator validation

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
