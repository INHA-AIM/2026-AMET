#!/usr/bin/env bash
set -e

# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
if [[ -f /workspace/install/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /workspace/install/setup.bash
fi

exec "$@"
