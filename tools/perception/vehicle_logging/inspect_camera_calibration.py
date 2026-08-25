#!/usr/bin/env python3
"""Print camera calibration and commanded pan/tilt values stored in ROS bags."""

from __future__ import annotations

import argparse
from collections import Counter
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


TOPICS = {"/camera/camera_info", "/camera/pan", "/camera/tilt", "/joint_states"}


def rounded(values, digits=6):
    return tuple(round(float(value), digits) for value in values)


def inspect_bag(path: Path) -> None:
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    topic_types = {
        item.name: item.type for item in reader.get_all_topics_and_types()
        if item.name in TOPICS
    }
    message_types = {name: get_message(kind) for name, kind in topic_types.items()}
    counts: dict[str, Counter] = {name: Counter() for name in topic_types}
    while reader.has_next():
        topic, raw, _stamp = reader.read_next()
        if topic not in message_types:
            continue
        message = deserialize_message(raw, message_types[topic])
        if topic == "/camera/camera_info":
            key = (
                int(message.width), int(message.height), message.distortion_model,
                rounded(message.k), rounded(message.d), rounded(message.r), rounded(message.p),
            )
        elif topic == "/joint_states":
            positions = dict(zip(message.name, message.position))
            key = tuple(
                (name, round(float(positions[name]), 6))
                for name in ("camera_pan_joint", "camera_tilt_joint")
                if name in positions
            )
            if not key:
                continue
        else:
            key = round(float(message.data), 6)
        counts[topic][key] += 1

    print(path)
    for topic in sorted(counts):
        print(f"  {topic}")
        for value, count in counts[topic].most_common():
            print(f"    {count:5d} x {value}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bags", nargs="+", type=Path)
    args = parser.parse_args()
    for bag in args.bags:
        inspect_bag(bag)


if __name__ == "__main__":
    main()
