#!/usr/bin/env python3
"""Dump a bag's /camera/image_raw/compressed frames as JPEGs for
replay_traffic_light.py (which reads <session>/dataset/images/*.jpg).

    python3 tools/perception/traffic_light/extract_camera_frames.py \
        data/sessions/20260826_023042_start_light_check

Writes the original JPEG bytes unchanged (no re-encode) into
<session>/dataset/images/0000.jpg, 0001.jpg, ...
"""

from __future__ import annotations

import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "tools" / "perception" / "dataset"))

from bag_reader import open_bag  # noqa: E402


def main() -> int:
    if len(sys.argv) != 2:
        print(f"usage: {sys.argv[0]} <session_dir>", file=sys.stderr)
        return 2
    session = Path(sys.argv[1])
    images_dir = session / "dataset" / "images"
    images_dir.mkdir(parents=True, exist_ok=True)

    count = 0
    with open_bag(session / "bag") as bag:
        for _, msg, _ in bag.messages(["/camera/image_raw/compressed"]):
            (images_dir / f"{count:04d}.jpg").write_bytes(bytes(msg.data))
            count += 1

    print(f"{count} frames -> {images_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
