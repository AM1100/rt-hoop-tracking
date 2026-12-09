#!/usr/bin/env python3
"""Measure rim tracking on the bundled top-cut interference scene.

The production tracker refuses every ``clipped`` frame with
``RIM_AT_IMAGE_EDGE``.  This tool explains that refusal: it replays the same
asset through the same ``RimTracker`` and records how much of the rim ellipse
is observable, whether the visible arc still supports edges, and whether the
non-edge gates (arc support, height) could pass if the image-edge gate were
ignored.

The fit below deliberately drops samples that leave the image before fitting,
so it is an optimistic "what if the edge gate were bypassed" diagnostic.  It is
not a measurement the production node publishes.
"""
import csv
import json
import math
from collections import Counter
from pathlib import Path

import cv2
import numpy as np

from hoop_tracking.detector import (
    FRAME_MARGIN_PX,
    MAX_EDGE_RMSE_PX,
    MAX_HEIGHT_RESIDUAL_M,
    MIN_ARC_SECTORS,
    MIN_EDGE_SAMPLES,
    RimTracker,
    _edge_observations,
    _fit_ellipse_robust,
)
from hoop_tracking.geometry import Camera, OPTICAL_TO_BASE, circle_poses, ellipse_samples

ROOT = Path(__file__).resolve().parents[1]
SCENE_ID = "clipped"
STAT_KEYS = (
    "visible_fraction",
    "top_cut_px",
    "visible_sectors",
    "strong_samples",
    "support_sectors",
    "seed_rmse_px",
    "fit_center_error_px",
    "fit_a_error_px",
    "fit_b_error_px",
    "inlier_count",
    "inlier_sectors",
    "inlier_rmse_px",
)


def frames(video, stamps):
    capture = cv2.VideoCapture(str(video))
    if not capture.isOpened():
        raise OSError(f"Cannot open {video}")
    try:
        with stamps.open(newline="") as stream:
            for row in csv.DictReader(stream):
                ok, bgr = capture.read()
                if not ok:
                    raise ValueError(f"{video.name} ended before its timestamp table")
                yield int(row["stamp_ns"]), int(row["elapsed_ns"]), bgr
        if capture.grab():
            raise ValueError(f"{video.name} has more video frames than timestamps")
    finally:
        capture.release()


def measure(case):
    config = json.loads((ROOT / "assets" / "scenes.json").read_text())
    scene = next(item for item in config["scenes"] if item["id"] == case)
    poses = ROOT / "assets" / "calibrated_poses.json"
    calibrated_poses = json.loads(poses.read_text()) if poses.exists() else {}
    camera = Camera.load(ROOT / "config" / scene["camera_config"])
    radius = config["rim_outer_diameter_m"] / 2
    height_difference = config["rim_center_height_m"] - scene["camera_height_m"]
    tracker = RimTracker(
        camera,
        scene["seed_px"],
        radius,
        height_difference,
        horizontal_distance=scene.get("tape_m"),
        calibrate_pose=scene.get("calibrate_pose", False),
        up_camera=calibrated_poses.get(scene["id"]),
    )
    scale = tracker.scale
    margin = FRAME_MARGIN_PX * scale
    sector_of = np.arange(96) // 8
    records = []
    previous = None
    for stamp, elapsed, bgr in frames(ROOT / "assets" / f"{case}.mp4",
                                      ROOT / "assets" / f"{case}.csv"):
        dt = 1.0 / config["fps"] if previous is None else (elapsed - previous) / 1e9
        previous = elapsed
        calibrated, observation = tracker.update(bgr, dt=dt)
        gray = cv2.cvtColor(calibrated, cv2.COLOR_BGR2GRAY)
        height, width = gray.shape
        kernel = 5 if scale > 1.5 else 3
        smooth = cv2.GaussianBlur(gray.astype(np.float32), (kernel, kernel), 0.65 * scale)
        seed = tracker.seed
        samples, normals = ellipse_samples(seed)
        inside = (
            (samples[:, 0] >= 0) & (samples[:, 0] < width)
            & (samples[:, 1] >= 0) & (samples[:, 1] < height)
        )
        edge_gate = (
            (samples.min(axis=0) >= margin).all()
            and (samples.max(axis=0) < np.array([width, height]) - margin).all()
        )
        top_cut = max(0.0, -float(samples[:, 1].min()))
        visible_sectors = int(np.count_nonzero(np.bincount(sector_of[inside], minlength=12)))

        points, contrast, inside_intensity = _edge_observations(smooth, seed, scale=scale)
        in_frame = (
            (points[:, 0] >= 0) & (points[:, 0] < width)
            & (points[:, 1] >= 0) & (points[:, 1] < height)
        )
        strong = (contrast >= 9.0) & in_frame
        if scale > 1.5:
            strong &= inside_intensity <= 115.0
        strong_count = int(strong.sum())
        support_sectors = int(
            np.count_nonzero(np.bincount(sector_of[strong], minlength=12) >= 2)
        )
        # Each sampled point sits on the seed normal, so its offset is the
        # perpendicular edge residual for that sample.
        offsets = np.einsum("ij,ij->i", points - samples, normals)

        fit = None
        if strong_count >= 12:
            fit = _fit_ellipse_robust(points[strong], seed, scale=scale)
        fit_record = {}
        arc_gate = height_gate = False
        range_m = None
        if fit is not None:
            curve, _ = ellipse_samples(fit)
            distances = np.linalg.norm(
                curve[:, None, :] - points[None, :, :], axis=2
            ).min(axis=0)
            inliers = strong & (distances < 2.4 * scale)
            count = int(inliers.sum())
            sectors = int(
                np.count_nonzero(inliers.reshape(12, 8).sum(axis=1) >= 2)
            )
            rmse = (
                float(np.sqrt(np.mean(distances[inliers] ** 2)))
                if count else math.nan
            )
            arc_gate = (
                count >= MIN_EDGE_SAMPLES
                and sectors >= MIN_ARC_SECTORS
                and rmse <= MAX_EDGE_RMSE_PX * scale
            )
            candidates = list(circle_poses(fit, tracker.camera.k, radius))
            pose = min(candidates, key=lambda item: abs(item[1] - height_difference),
                       default=None)
            if pose is not None:
                height_gate = abs(pose[1] - height_difference) <= MAX_HEIGHT_RESIDUAL_M
                base = OPTICAL_TO_BASE @ pose[0]
                range_m = float(math.hypot(base[0], base[1]))
            fit_record = {
                "fit_cx": float(fit[0]),
                "fit_cy": float(fit[1]),
                "fit_a": float(fit[2]),
                "fit_b": float(fit[3]),
                "fit_center_error_px": float(math.hypot(fit[0] - seed[0], fit[1] - seed[1])),
                "fit_a_error_px": float(fit[2] - seed[2]),
                "fit_b_error_px": float(fit[3] - seed[3]),
                "inlier_count": count,
                "inlier_sectors": sectors,
                "inlier_rmse_px": rmse,
            }
        record = {
            "stamp_ns": stamp,
            "elapsed_ns": elapsed,
            "status": observation.status,
            "reason": observation.reason,
            "seed_cx": float(seed[0]),
            "seed_cy": float(seed[1]),
            "seed_a": float(seed[2]),
            "seed_b": float(seed[3]),
            "seed_angle_rad": float(seed[4]),
            "visible_fraction": float(inside.mean()),
            "top_cut_px": top_cut,
            "visible_sectors": visible_sectors,
            "strong_samples": strong_count,
            "support_sectors": support_sectors,
            "seed_rmse_px": (
                float(np.sqrt(np.mean(offsets[strong] ** 2))) if strong_count else math.nan
            ),
            "edge_gate_pass": bool(edge_gate),
            "arc_gate_pass": bool(arc_gate),
            "height_gate_pass": bool(height_gate),
            "diagnostic_range_m": range_m,
            **fit_record,
        }
        records.append(record)
    return scene, records


def stats(values):
    values = [value for value in values if value is not None and math.isfinite(value)]
    if not values:
        return None
    values = np.asarray(values, dtype=float)
    return {
        "min": float(values.min()),
        "median": float(np.median(values)),
        "max": float(values.max()),
        "mean": float(values.mean()),
        "std": float(values.std()),
    }


def summarise(scene, records):
    states = Counter(record["status"] for record in records)
    reasons = Counter(record["reason"] for record in records)
    summary = {
        "scene": scene["id"],
        "title": scene["title"],
        "frames": len(records),
        "duration_s": records[-1]["elapsed_ns"] / 1e9,
        "measured": states.get("MEASURED", 0),
        "invalid": states.get("INVALID", 0),
        "invalid_reasons": dict(reasons),
        "edge_gate_pass_frames": sum(record["edge_gate_pass"] for record in records),
        "arc_gate_pass_frames": sum(record["arc_gate_pass"] for record in records),
        "height_gate_pass_frames": sum(record["height_gate_pass"] for record in records),
        "diagnostic_measure_frames": sum(
            record["edge_gate_pass"] and record["arc_gate_pass"] and record["height_gate_pass"]
            for record in records
        ),
        "seed_center_x_range_px": [
            min(record["seed_cx"] for record in records),
            max(record["seed_cx"] for record in records),
        ],
        "seed_center_y_range_px": [
            min(record["seed_cy"] for record in records),
            max(record["seed_cy"] for record in records),
        ],
    }
    for key in STAT_KEYS:
        summary[key] = stats(record.get(key) for record in records)
    summary["diagnostic_range_m"] = stats(
        record["diagnostic_range_m"] for record in records
    )
    return summary


def write(records, summary):
    destination = ROOT / "runs" / "interference"
    destination.mkdir(parents=True, exist_ok=True)
    columns = [
        "stamp_ns", "elapsed_ns", "status", "reason",
        "seed_cx", "seed_cy", "seed_a", "seed_b", "seed_angle_rad",
        "visible_fraction", "top_cut_px", "visible_sectors",
        "strong_samples", "support_sectors", "seed_rmse_px",
        "fit_cx", "fit_cy", "fit_a", "fit_b",
        "fit_center_error_px", "fit_a_error_px", "fit_b_error_px",
        "inlier_count", "inlier_sectors", "inlier_rmse_px",
        "edge_gate_pass", "arc_gate_pass", "height_gate_pass",
        "diagnostic_range_m",
    ]
    with (destination / "observations.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(columns)
        for record in records:
            writer.writerow([
                "" if record.get(column) is None else record.get(column)
                for column in columns
            ])
    (destination / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    scene, records = measure(SCENE_ID)
    write(records, summarise(scene, records))
