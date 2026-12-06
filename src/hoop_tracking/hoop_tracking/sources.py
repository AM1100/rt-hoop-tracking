import csv
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from sensor_msgs.msg import Image


@dataclass(frozen=True)
class Frame:
    stamp_ns: int
    elapsed_ns: int
    bgr: np.ndarray


def bag_frames(bag: Path, image_topic, fps, keep_rows):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    reader.set_filter(rosbag2_py.StorageFilter(topics=[image_topic]))
    first_received = None
    next_sample = 0
    step = 1_000_000_000 // fps
    try:
        while reader.has_next():
            _, payload, received = reader.read_next()
            if first_received is None:
                first_received = received
            elapsed = received - first_received
            if elapsed < next_sample:
                continue
            next_sample = (elapsed // step + 1) * step
            message = deserialize_message(payload, Image)
            if message.encoding not in ("rgb8", "bgr8"):
                raise ValueError(f"Unsupported camera encoding: {message.encoding}")
            rows = np.frombuffer(message.data, np.uint8).reshape(message.height, message.step)
            pixels = rows[:, : 3 * message.width].reshape(message.height, message.width, 3)
            bgr = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR) if message.encoding == "rgb8" else pixels.copy()
            bgr[:keep_rows[0]] = 0
            bgr[keep_rows[1]:] = 0
            stamp = message.header.stamp
            yield Frame(stamp.sec * 1_000_000_000 + stamp.nanosec, elapsed, bgr)
    finally:
        if hasattr(reader, "close"):
            reader.close()


def clip_frames(asset_dir: Path, scene_id):
    capture = cv2.VideoCapture(str(asset_dir / f"{scene_id}.mp4"))
    if not capture.isOpened():
        raise OSError(f"Cannot open replay clip {scene_id}")
    try:
        with (asset_dir / f"{scene_id}.csv").open(newline="") as stream:
            for row in csv.DictReader(stream):
                received, frame = capture.read()
                if not received:
                    raise ValueError(f"Video ended before timestamp index in {scene_id}")
                yield Frame(int(row["stamp_ns"]), int(row["elapsed_ns"]), frame)
            if capture.grab():
                raise ValueError(f"Unexpected extra video frame in {scene_id}")
    finally:
        capture.release()
