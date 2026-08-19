#!/usr/bin/env bash
set -euo pipefail

mode="${1:---quick}"
if [[ "${mode}" != "--quick" && "${mode}" != "--full" ]]; then
  echo "Usage: $0 [--quick|--full]" >&2
  exit 2
fi

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${repo_root}"

mapfile -t shell_files < <(find . -type f -name '*.sh' \
  -not -path './build/*' -not -path './install/*' -not -path './log/*')
bash -n "${shell_files[@]}"
if command -v shellcheck >/dev/null 2>&1; then
  shellcheck "${shell_files[@]}" .githooks/pre-push
fi

python3 -m compileall -q src
PYTHONPATH="src/amet_planning:src/amet_control${PYTHONPATH:+:${PYTHONPATH}}" \
  python3 -m unittest discover -s src/amet_planning/test -p 'test_*.py'
PYTHONPATH="src/amet_planning:src/amet_control${PYTHONPATH:+:${PYTHONPATH}}" \
  python3 -m unittest discover -s src/amet_control/test -p 'test_*.py'

python3 - <<'PY'
from pathlib import Path
from xml.etree import ElementTree

packages = sorted(Path("src").glob("*/package.xml"))
expected = {
    "amet_msgs", "amet_perception", "amet_planning", "amet_control", "amet_bringup"
}
found = set()
for package_xml in packages:
    root = ElementTree.parse(package_xml).getroot()
    name = root.findtext("name")
    if not name:
        raise SystemExit(f"missing package name: {package_xml}")
    found.add(name)
if found != expected:
    raise SystemExit(f"package set mismatch: expected={expected}, found={found}")
PY

# Personal paths and common secret forms must never enter tracked team content.
if rg -n -P '/home/(?!(?:physicar|ros)(?:/|\b))|/Users/|[A-Za-z]:\\\\|wsl\.localhost' . \
    --hidden --glob '!.git/**' --glob '!build/**' --glob '!install/**' \
    --glob '!log/**' --glob '!scripts/check.sh'; then
  echo "Personal absolute path detected." >&2
  exit 1
fi
if rg -n '(BEGIN (RSA|OPENSSH|EC) PRIVATE KEY|gh[pousr]_[A-Za-z0-9]{20,})' . \
    --hidden --glob '!.git/**' --glob '!build/**' --glob '!install/**' \
    --glob '!log/**' --glob '!scripts/check.sh'; then
  echo "Possible secret detected." >&2
  exit 1
fi

if command -v colcon >/dev/null 2>&1 && [[ -f /opt/ros/jazzy/setup.bash ]]; then
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  set -u
  colcon build --symlink-install --event-handlers console_direct+
  set +u
  # shellcheck disable=SC1091
  source install/setup.bash
  set -u
  colcon test --event-handlers console_direct+
  colcon test-result --verbose
else
  echo "ROS 2 Jazzy/colcon unavailable; completed structural quick checks."
  [[ "${mode}" == "--quick" ]] || {
    echo "Full checks require the development container." >&2
    exit 1
  }
fi

if [[ "${mode}" == "--full" ]]; then
  ./scripts/mock_e2e.sh
fi
