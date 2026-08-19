#!/usr/bin/env bash
set -euo pipefail

repo_root="$(git rev-parse --show-toplevel)"
git -C "${repo_root}" config core.hooksPath .githooks

echo "Installed repository hooks from .githooks"
echo "Next: docker compose build dev"
