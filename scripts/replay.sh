#!/usr/bin/env bash
# Recorded planning messages only. No ROS node, DDS writer or vehicle connection.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
[[ $# == 1 ]] || { echo 'Usage: ./run.sh replay SESSION_OR_BAG_DIR' >&2; exit 2; }
bag="$1"
if [[ "$bag" != */* && ! -d "$bag" ]]; then
  bag="${AMET_SESSION_ROOT:-$root/data/sessions}/$bag"
fi
if [[ -d "$bag/bag" ]]; then bag="$bag/bag"; fi
[[ -f "$bag/metadata.yaml" ]] || { echo "Missing bag metadata in $bag" >&2; exit 2; }
bag="$(realpath -e -- "$bag")"
tmp="$(mktemp -d)"
trap 'rm -rf -- "$tmp"' EXIT
# Use the message definitions embedded in the MCAP for old simulator recordings.
export AMET_BAG_BACKEND="${AMET_BAG_BACKEND:-rosbags}"
python=python3
if [[ -x "$root/.venv/bin/python" ]]; then python="$root/.venv/bin/python"; fi
if [[ "$AMET_BAG_BACKEND" == rosbags ]] && ! "$python" -c 'import rosbags' 2>/dev/null; then
  echo 'Install rosbags in .venv as described in README.md.' >&2
  exit 1
fi
"$python" "$root/tools/perception/lane/extract_replay_frames.py" "$bag" "$tmp/frames.txt"
[[ -s "$tmp/frames.txt" ]] || { echo 'No planning_lane frames in this recording.' >&2; exit 1; }
src="$root/src/amet_planning_control/src"
"${CXX:-c++}" -std=c++17 -O2 -I"$src" "$src/lane_replay_probe.cpp" \
  "$src"/{Global,Control,CollisionCheck,Planning}/*.cpp -o "$tmp/probe"
"$tmp/probe" "$tmp/frames.txt" --cruise-speed 0.6 --maximum-speed 0.8 > "$tmp/commands.tsv"
[[ -s "$tmp/commands.tsv" ]]
out="$root/runs/replay"
mkdir -p "$out"
id="$(basename "$bag")"
if [[ "$id" == bag ]]; then id="$(basename "$(dirname "$bag")")"; fi
target="$(mktemp -d "$out/$id-XXXXXX")"
mv "$tmp/commands.tsv" "$target/"
echo "$(wc -l < "$target/commands.tsv") frames -> $target/commands.tsv"
