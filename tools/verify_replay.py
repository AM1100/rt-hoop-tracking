#!/usr/bin/env python3
"""Verify published ROS observations against the bundled source timestamps."""
import csv
import json
import math
import os
from pathlib import Path
import subprocess
from time import monotonic

from hoop_interfaces.msg import HoopEstimate
from hoop_tracking.geometry import Camera, OPTICAL_TO_BASE, circle_poses, fit_ellipse
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from tf2_msgs.msg import TFMessage

ROOT = Path(__file__).resolve().parents[1]


def verify_geometry():
    camera = Camera.load(ROOT / "config" / "astra_pro_color_640x480.yaml")
    center = np.array([-0.14, -0.32, 1.72])
    normal = np.array([0.0, -0.87, 0.49])
    normal /= np.linalg.norm(normal)
    side = np.array([1.0, 0.0, 0.0])
    theta = np.linspace(0, 2 * np.pi, 120, endpoint=False)
    circle = center + 0.25 * (
        np.cos(theta)[:, None] * side + np.sin(theta)[:, None] * np.cross(normal, side)
    )
    projected = circle @ camera.k.T
    ellipse = fit_ellipse(projected[:, :2] / projected[:, 2:3])
    recovered = [point for point, _ in circle_poses(ellipse, camera.k, 0.25)]
    assert min(np.linalg.norm(point - center) for point in recovered) < 1e-4
    assert np.allclose(OPTICAL_TO_BASE @ center, [1.72, 0.14, 0.32])


def receive_replay(output):
    os.environ.setdefault("ROS_DOMAIN_ID", "86")
    os.environ.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    rclpy.init()
    node = rclpy.create_node("verify_hoop_replay")
    data = []
    transforms = []
    panels = []
    node.create_subscription(HoopEstimate, "/hoop/estimate", data.append, 1024)
    node.create_subscription(
        TFMessage, "/tf_static", transforms.append,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )

    def check_image(message):
        panels.append((message.width, message.height, message.encoding))
        node.destroy_subscription(image_subscriber)

    image_subscriber = node.create_subscription(Image, "/hoop/replay_image", check_image, qos_profile_sensor_data)
    try:
        with (output / "launch.log").open("w") as log:
            with subprocess.Popen(
                [str(ROOT / "replay.sh"), "rate:=4.0"],
                cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
            ) as process:
                deadline = monotonic() + 100
                try:
                    while process.poll() is None:
                        if monotonic() > deadline:
                            raise TimeoutError("Replay did not finish within 100 seconds")
                        rclpy.spin_once(node, timeout_sec=0.1)
                    for _ in range(20):
                        rclpy.spin_once(node, timeout_sec=0.02)
                    if process.returncode:
                        raise RuntimeError(f"Replay failed. Read {output / 'launch.log'}")
                finally:
                    if process.poll() is None:
                        process.terminate()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    assert panels == [(1280, 720, "bgr8")], panels
    tf = [
        t for message in transforms for t in message.transforms
        if t.header.frame_id == "base_link" and t.child_frame_id == "camera_color_optical_frame"
    ]
    assert tf, "Missing body-to-optical transform"
    q = tf[-1].transform.rotation
    assert np.allclose([q.x, q.y, q.z, q.w], [-0.5, 0.5, -0.5, 0.5])
    return data


def summarise(messages, output):
    expected = json.loads((ROOT / "assets" / "scenes.json").read_text())
    summary = {}
    assert {message.scene for message in messages} == {scene["id"] for scene in expected["scenes"]}
    with (output / "observations.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["scene", "stamp_ns", "frame_id", "state", "reason", "x_m", "y_m", "z_m", "range_m"])
        for scene in expected["scenes"]:
            case = scene["id"]
            relevant = [message for message in messages if message.scene == case]
            with (ROOT / "assets" / f"{case}.csv").open(newline="") as stream:
                timestamps = list(csv.DictReader(stream))
            actual_stamps = [m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec for m in relevant]
            assert actual_stamps == [int(row["stamp_ns"]) for row in timestamps], case
            measured, static, reasons = [], [], set()
            for stamp, message, row in zip(actual_stamps, relevant, timestamps):
                assert message.header.frame_id == "base_link"
                point = message.position
                position = (point.x, point.y, point.z)
                assert message.status in (HoopEstimate.MEASURED, HoopEstimate.INVALID)
                if message.status == HoopEstimate.MEASURED:
                    assert all(map(math.isfinite, position)) and point.x > 0
                    assert math.isfinite(message.horizontal_range_m)
                    measured.append(message.horizontal_range_m)
                    if int(row["elapsed_ns"]) < 5_000_000_000:
                        static.append(message.horizontal_range_m)
                else:
                    assert all(map(math.isnan, position)) and math.isnan(message.horizontal_range_m)
                    reasons.add(message.reason)
                writer.writerow([case, stamp, message.header.frame_id, message.status, message.reason,
                                 *position, message.horizontal_range_m])
            summary[case] = {
                "frames": len(relevant),
                "measured": len(measured),
                "invalid": len(relevant) - len(measured),
                "invalid_reasons": sorted(reasons),
            }
            if case == "near":
                assert len(measured) >= 0.9 * len(relevant), summary[case]
                median = float(np.median(static))
                assert abs(median - scene["tape_m"]) < 0.12, median
                summary[case]["first_5s_horizontal_median_m"] = median
            else:
                expected_reason = "RIM_TOO_SMALL" if case == "far" else "RIM_AT_IMAGE_EDGE"
                assert not measured and reasons == {expected_reason}, summary[case]
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    verify_geometry()
    destination = ROOT / "runs" / "verification"
    destination.mkdir(parents=True, exist_ok=True)
    summarise(receive_replay(destination), destination)
