#!/usr/bin/env bash
set -euo pipefail

usage() {
  cat <<'EOF'
Usage: bash tools/perception/vehicle_logging/record_vehicle_bag.sh <location> <lighting> <scenario>

Example:
  bash tools/perception/vehicle_logging/record_vehicle_bag.sh coex day lane_follow

The output name is generated as:
  YYYYMMDD_HHMMSS_<location>_<lighting>_<scenario>_takeNN/bag

Use lowercase ASCII letters, numbers, '_' or '-' in each name field.
EOF
}

if [[ $# -ne 3 ]]; then
  usage >&2
  exit 2
fi

validate_name() {
  local label="$1"
  local value="$2"
  if [[ ! "$value" =~ ^[a-z0-9][a-z0-9_-]*$ ]]; then
    echo "ERROR: $label='$value' is invalid; use lowercase letters, numbers, '_' or '-'." >&2
    exit 2
  fi
}

location="$1"
lighting="$2"
scenario="$3"
validate_name location "$location"
validate_name lighting "$lighting"
validate_name scenario "$scenario"

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
session_root="${AMET_SESSION_ROOT:-$repo_root/data/sessions}"
name_key="${location}_${lighting}_${scenario}"
mkdir -p "$session_root"

max_take=0
shopt -s nullglob
for existing in "$session_root"/*_"$name_key"_take[0-9][0-9]; do
  base="$(basename "$existing")"
  take_text="${base##*_take}"
  take_number=$((10#$take_text))
  if (( take_number > max_take )); then
    max_take=$take_number
  fi
done
shopt -u nullglob

next_take=$((max_take + 1))
take_label="$(printf 'take%02d' "$next_take")"
stamp="$(date +%Y%m%d_%H%M%S)"
session_name="${stamp}_${name_key}_${take_label}"
bag_path="$session_root/$session_name/bag"

topics=(
  /camera/image_raw/compressed
  /scan_filtered
  /odom
  /imu
  /cmd_vel
)

if [[ -n "${EXTRA_TOPICS:-}" ]]; then
  # shellcheck disable=SC2206
  extra_topics=(${EXTRA_TOPICS})
  topics+=("${extra_topics[@]}")
fi

echo "Session : $session_name"
echo "Bag     : $bag_path"
echo "Topics  : ${topics[*]}"
echo "Stop    : Ctrl+C"
echo

exec ros2 bag record \
  --storage sqlite3 \
  -o "$bag_path" \
  "${topics[@]}"
