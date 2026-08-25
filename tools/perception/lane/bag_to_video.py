#!/usr/bin/env python3
"""Write a session's camera stream to a video so a person can judge the driving.

Why this exists
---------------
Choosing which bag to tune perception against is a judgement no metric makes
well.  Cumulative yaw says a lap happened; it does not say the lap was driven
cleanly, and the 2026-08-25 hand-driven laps were weaved on purpose to collect
varied training images.  Watching them is the only way to tell "went round the
track" from "went round the track the way we want the car to".

The overlay carries what the odometry knows -- speed, distance, cumulative yaw,
and whether the run was autonomous -- so a stretch that looks odd can be placed
without opening the bag again.

    python3 tools/perception/lane/bag_to_video.py --min-turn-deg 300
    python3 tools/perception/lane/bag_to_video.py --session data/sessions/<name>
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
CAMERA_TOPIC = "/camera/image_raw/compressed"
FPS = 15.0


def read_session(session: Path):
    from rosbags.highlevel import AnyReader

    frames, odom, has_cmd = [], [], False
    with AnyReader([session / "bag"]) as reader:
        start = reader.start_time
        has_cmd = any(c.topic == "/cmd_vel" and c.msgcount > 0 for c in reader.connections)
        wanted = {CAMERA_TOPIC, "/odom"}
        connections = [c for c in reader.connections if c.topic in wanted]
        for connection, stamp, raw in reader.messages(connections=connections):
            message = reader.deserialize(raw, connection.msgtype)
            seconds = (stamp - start) / 1e9
            if connection.topic == "/odom":
                q = message.pose.pose.orientation
                odom.append((seconds, message.pose.pose.position.x,
                             message.pose.pose.position.y,
                             math.atan2(2 * (q.w * q.z + q.x * q.y),
                                        1 - 2 * (q.y * q.y + q.z * q.z)),
                             message.twist.twist.linear.x))
            else:
                frames.append((seconds, bytes(message.data)))
    return frames, np.array(odom) if odom else np.zeros((0, 5)), has_cmd


def summarise(odom: np.ndarray) -> dict:
    if len(odom) < 2:
        return {"turn_deg": 0.0, "distance_m": 0.0}
    yaw = np.unwrap(odom[:, 3])
    steps = np.hypot(np.diff(odom[:, 1]), np.diff(odom[:, 2]))
    return {
        "turn_deg": float(math.degrees(yaw[-1] - yaw[0])),
        "distance_m": float(steps.sum()),
        "cumulative_turn": np.concatenate([[0.0], np.degrees(np.diff(yaw)).cumsum()]),
        "cumulative_distance": np.concatenate([[0.0], steps.cumsum()]),
    }


def write_video(session: Path, out: Path, stats: dict, frames, odom, has_cmd) -> bool:
    if not frames:
        return False
    first = cv2.imdecode(np.frombuffer(frames[0][1], np.uint8), cv2.IMREAD_COLOR)
    if first is None:
        return False
    height, width = first.shape[:2]
    writer = cv2.VideoWriter(str(out), cv2.VideoWriter_fourcc(*"mp4v"), FPS,
                             (width, height + 30))
    if not writer.isOpened():
        return False
    mode = "AUTO" if has_cmd else "MANUAL"
    times = odom[:, 0] if len(odom) else np.zeros(1)
    for seconds, payload in frames:
        image = cv2.imdecode(np.frombuffer(payload, np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            continue
        speed = float(np.interp(seconds, times, odom[:, 4])) if len(odom) else 0.0
        turn = (float(np.interp(seconds, times, stats["cumulative_turn"]))
                if len(odom) else 0.0)
        distance = (float(np.interp(seconds, times, stats["cumulative_distance"]))
                    if len(odom) else 0.0)
        canvas = cv2.copyMakeBorder(image, 30, 0, 0, 0, cv2.BORDER_CONSTANT,
                                    value=(28, 28, 28))
        cv2.putText(canvas, f"{session.name}  [{mode}]", (6, 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.35, (235, 235, 235), 1, cv2.LINE_AA)
        cv2.putText(canvas,
                    f"t {seconds:6.1f}s   v {speed:+5.2f} m/s   "
                    f"{distance:5.1f} m   yaw {turn:+6.0f} deg",
                    (6, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.35,
                    (120, 220, 120) if abs(speed) > 0.05 else (120, 120, 220),
                    1, cv2.LINE_AA)
        writer.write(canvas)
    writer.release()
    return True


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--session", help="one session; default is every lap-length one")
    parser.add_argument("--min-turn-deg", type=float, default=300.0,
                        help="net yaw change that counts as having gone round")
    parser.add_argument("--out-dir", default="data/captures/laps")
    args = parser.parse_args()

    if args.session:
        sessions = [Path(args.session)]
    else:
        sessions = sorted((REPO_ROOT / "data" / "sessions").glob("2026*"))
    out_dir = REPO_ROOT / args.out_dir if not Path(args.out_dir).is_absolute() \
        else Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    written = []
    for session in sessions:
        if not (session / "bag").exists():
            continue
        try:
            frames, odom, has_cmd = read_session(session)
        except Exception as error:                       # a truncated bag is not fatal
            print(f"{session.name}: unreadable ({type(error).__name__})")
            continue
        stats = summarise(odom)
        if not args.session and abs(stats["turn_deg"]) < args.min_turn_deg:
            continue
        out = out_dir / f"{session.name.replace(' ', '_')}.mp4"
        if write_video(session, out, stats, frames, odom, has_cmd):
            written.append((session.name, stats, out, has_cmd, len(frames)))
            print(f"{session.name:44s} {'AUTO' if has_cmd else 'MANUAL':6s} "
                  f"{len(frames):5d}f  {stats['distance_m']:5.1f} m  "
                  f"yaw {stats['turn_deg']:+6.0f} deg -> {out.name}")
        else:
            print(f"{session.name}: no video written")

    if not written:
        print("nothing matched; lower --min-turn-deg")
        return
    print(f"\n{len(written)} videos in {out_dir}")
    print("Net yaw says a lap happened, not that it was driven the way the car "
          "should drive.\nWatch before choosing which one to tune against.")


if __name__ == "__main__":
    main()
