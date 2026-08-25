#!/usr/bin/env bash
set -euo pipefail

# No-traffic-light operation: do not start the detector and release the
# Planning & Control start gate immediately. All sensor stale-stop and motion
# safety checks remain active in the normal integrated pipeline.
export AMET_START_DETECTOR=false
export AMET_REQUIRE_GREEN_START=false

script_root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec "${script_root}/run.sh" "$@"
