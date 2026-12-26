#!/usr/bin/env python3
"""Validate the ROS 1/ROS 2 bridge topic contract without robot hardware."""
import argparse
from pathlib import Path
import re
import subprocess

import yaml


TOPIC_NAME = re.compile(r"/[A-Za-z_][A-Za-z0-9_]*(?:/[A-Za-z_][A-Za-z0-9_]*)*")
MESSAGE_TYPE = re.compile(r"[a-z][a-z0-9_]*/msg/[A-Z][A-Za-z0-9]*")
DEFAULT_CONFIG = Path(__file__).resolve().parents[1] / "docker" / "bridge.yml"


def topics_from_file(path):
    config = yaml.safe_load(path.read_text())
    topics = config.get("topics") if isinstance(config, dict) else None
    if not isinstance(topics, list) or not topics:
        raise ValueError("Expected a nonempty 'topics' list.")

    known = {}
    for position, entry in enumerate(topics, start=1):
        if not isinstance(entry, dict):
            raise ValueError(f"Topic #{position} must be a mapping.")
        topic, message = entry.get("topic"), entry.get("type")
        if not isinstance(topic, str) or not TOPIC_NAME.fullmatch(topic):
            raise ValueError(f"Topic #{position} must be an absolute ROS topic name.")
        if topic in known:
            raise ValueError(f"Duplicate bridge topic: {topic}.")
        if not isinstance(message, str) or not MESSAGE_TYPE.fullmatch(message):
            raise ValueError(f"{topic} must use a ROS 2 package/msg/Type.")
        size = entry.get("queue_size", 100)
        if type(size) is not int or size <= 0:
            raise ValueError(f"{topic} must use a positive integer queue size.")
        known[topic] = message
    return known


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", nargs="?", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--ros2", action="store_true", help="Check message availability in a sourced ROS 2 environment.")
    args = parser.parse_args()
    try:
        topics = topics_from_file(args.config)
        if args.ros2:
            for message in sorted(set(topics.values())):
                subprocess.run(["ros2", "interface", "show", message], check=True, stdout=subprocess.DEVNULL)
    except (ValueError, OSError, yaml.YAMLError, subprocess.CalledProcessError) as error:
        parser.exit(1, f"Bridge check failed: {error}\n")
    for topic, message in topics.items():
        print(f"{topic}: {message}")
    print(f"PASS: {len(topics)} unique bridge topics")


if __name__ == "__main__":
    main()
