#!/usr/bin/env python3
"""Re-label the synthetic top-cut clip from the native near tracking.

The 640x480 cropped tracker drifts left once the rim approaches the top-right
corner: at 15.03 s its centre is about 18 px left of the manually marked rim.
The same frames are a deterministic crop/scale/shift of the 1080p near clip,
whose tracker keeps the full rim in view.  Its per-frame ellipses are mapped
through the same transform and used as the re-labelled trajectory.

The red 15 s mark in ``media/top_cut_15s_marked.png`` is read back only as a
check: its centre and lower arc agree with the mapped near ellipse.  The upper
arc is outside the cropped frame, so that part of the mark cannot constrain
the full ellipse.

Outputs:
    runs/near_top_cut_relabelled.mp4
    runs/synthetic_near/observations_near_top_cut_relabelled.csv
    runs/synthetic_near/summary_relabelled.json
    media/top_cut_15s_compare.jpg
"""
import csv
import json
import math
from pathlib import Path
import sys

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import synthesize_near_cases as synth
from hoop_tracking.detector import (
    FRAME_MARGIN_PX,
    MINOR_MIN_PX,
    Observation,
    RimTracker,
)
from hoop_tracking.geometry import Camera, ellipse_samples, fit_ellipse
from hoop_tracking.panel import render

ROOT = Path(__file__).resolve().parents[1]
MARK = ROOT / "media" / "top_cut_15s_marked.png"
OLD = ROOT / "runs" / "synthetic_near" / "observations_near_top_cut.csv"
VIDEO = ROOT / "runs" / "near_top_cut_relabelled.mp4"
DATA = ROOT / "runs" / "synthetic_near"
PEN = np.array([27, 27, 230], dtype=int)
COLUMNS = (
    "stamp_ns", "elapsed_ns", "status", "reason",
    "cx", "cy", "a", "b", "angle_rad", "short_axis_px",
    "arc_sectors", "rmse_px", "horizontal_range_m",
    "x", "y", "z", "old_cx", "old_cy", "center_jump_px",
)


def read_mark(path):
    image = cv2.imread(str(path))
    if image is None:
        raise OSError(f"Cannot open {path}")
    blue, green, red = cv2.split(image)
    mask = (
        (np.abs(blue.astype(int) - PEN[0]) < 8)
        & (np.abs(green.astype(int) - PEN[1]) < 8)
        & (np.abs(red.astype(int) - PEN[2]) < 12)
    )
    ys, xs = np.where(mask)
    if len(xs) < 100:
        raise ValueError(f"No red pen pixels found in {path}")
    scale = image.shape[1] / 640.0
    ellipse = fit_ellipse(np.column_stack((xs, ys)).astype(np.float32))
    return ellipse / np.array([scale, scale, scale, scale, 1.0])


def map_ellipse(ellipse):
    scale = synth.TOP_SCALE
    return np.array([
        (ellipse[0] - synth.CROP_X) * scale,
        ellipse[1] * scale - synth.SHIFT_PX,
        ellipse[2] * scale,
        ellipse[3] * scale,
        ellipse[4],
    ])


def relabel(ellipse, near_observation):
    samples, _ = ellipse_samples(ellipse)
    margin = FRAME_MARGIN_PX
    if (samples.min(axis=0) < margin).any() or (
        samples.max(axis=0) >= np.array([synth.OUT_WIDTH, synth.OUT_HEIGHT]) - margin
    ).any():
        return Observation("RIM_AT_IMAGE_EDGE", ellipse)
    if 2 * ellipse[3] < MINOR_MIN_PX:
        return Observation("RIM_TOO_SMALL", ellipse)
    return Observation(
        "ARC_AND_SCALE_OK", ellipse,
        center=None if near_observation.center is None else near_observation.center.copy(),
        horizontal_range=near_observation.horizontal_range,
        arc_sectors=near_observation.arc_sectors,
        rmse=near_observation.rmse,
    )


def native_near():
    config = json.loads((synth.ASSETS / "scenes.json").read_text())
    poses = json.loads((synth.ASSETS / "calibrated_poses.json").read_text())
    scene = next(item for item in config["scenes"] if item["id"] == "near")
    camera = Camera.load(ROOT / "config" / scene["camera_config"])
    tracker = RimTracker(
        camera, np.asarray(scene["seed_px"], dtype=float),
        config["rim_outer_diameter_m"] / 2,
        config["rim_center_height_m"] - scene["camera_height_m"],
        horizontal_distance=scene["tape_m"], calibrate_pose=True,
        up_camera=poses["near"],
    )
    previous = None
    for stamp, elapsed, bgr in synth.near_frames():
        dt = 1.0 / 12.0 if previous is None else (elapsed - previous) / 1e9
        previous = elapsed
        _, observation = tracker.update(bgr, dt=dt)
        yield synth.Sample(stamp, elapsed), observation, bgr


def old_centres():
    if not OLD.exists():
        return []
    with OLD.open(newline="") as stream:
        return [
            (float(row["cx"]), float(row["cy"]))
            for row in csv.DictReader(stream)
        ]


def stats(values):
    values = [value for value in values if value is not None and math.isfinite(value)]
    if not values:
        return None
    array = np.asarray(values, dtype=float)
    return {"min": float(array.min()), "median": float(np.median(array)), "max": float(array.max())}


def main():
    config = json.loads((synth.ASSETS / "scenes.json").read_text())
    mark_ellipse = read_mark(MARK)
    old = old_centres()
    rows = list(csv.DictReader((synth.ASSETS / "near.csv").open()))
    mark_index = min(
        range(len(rows)),
        key=lambda index: abs(int(rows[index]["elapsed_ns"]) - 15_000_000_000),
    )

    scene = {
        "id": "near_top_cut_relabelled",
        "title": "Phone 1080p near / rim cut at top (re-labelled from 15 s mark)",
    }
    camera = synth.top_cut_camera(
        Camera.load(ROOT / "config" / "phone_find_x9_pro_calibrated.yaml"),
        synth.SHIFT_PX,
    )
    video = synth.open_video(VIDEO)
    records = []
    statuses = {}
    frames = {}
    try:
        for index, (sample, near_observation, bgr) in enumerate(native_near()):
            ellipse = map_ellipse(near_observation.ellipse)
            observation = relabel(ellipse, near_observation)
            statuses[observation.status] = statuses.get(observation.status, 0) + 1
            frame = synth.top_cut_frame(bgr, synth.SHIFT_PX)
            if index == mark_index:
                frames["mark"] = frame.copy()
            panel = render(frame, scene, sample, observation, camera)
            video.stdin.write(memoryview(panel))
            old_cx, old_cy = old[index] if index < len(old) else (math.nan, math.nan)
            position = observation.center
            records.append({
                "stamp_ns": sample.stamp_ns,
                "elapsed_ns": sample.elapsed_ns,
                "status": observation.status,
                "reason": observation.reason,
                "cx": float(ellipse[0]),
                "cy": float(ellipse[1]),
                "a": float(ellipse[2]),
                "b": float(ellipse[3]),
                "angle_rad": float(ellipse[4]),
                "short_axis_px": float(2 * ellipse[3]),
                "arc_sectors": int(observation.arc_sectors),
                "rmse_px": float(observation.rmse),
                "horizontal_range_m": float(observation.horizontal_range),
                "x": None if position is None else float(position[0]),
                "y": None if position is None else float(position[1]),
                "z": None if position is None else float(position[2]),
                "old_cx": old_cx,
                "old_cy": old_cy,
                "center_jump_px": float(math.hypot(ellipse[0] - old_cx, ellipse[1] - old_cy))
                if math.isfinite(old_cx) else math.nan,
            })
    finally:
        video.stdin.close()
        if video.wait() != 0:
            raise RuntimeError(f"FFmpeg failed to write {VIDEO}")

    DATA.mkdir(parents=True, exist_ok=True)
    write_csv = DATA / "observations_near_top_cut_relabelled.csv"
    with write_csv.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(COLUMNS)
        for record in records:
            writer.writerow([
                "" if record[column] is None or (
                    isinstance(record[column], float) and not math.isfinite(record[column])
                ) else record[column]
                for column in COLUMNS
            ])

    mark_record = records[mark_index]
    mark_mapped = np.array([mark_record["cx"], mark_record["cy"],
                            mark_record["a"], mark_record["b"],
                            mark_record["angle_rad"]])
    summary = {
        "scene": scene["id"],
        "title": scene["title"],
        "frames": len(records),
        "duration_s": records[-1]["elapsed_ns"] / 1e9,
        "measured": statuses.get("MEASURED", 0),
        "invalid": statuses.get("INVALID", 0),
        "invalid_reasons": {
            reason: sum(row["reason"] == reason for row in records
                        if row["status"] == "INVALID")
            for reason in sorted({row["reason"] for row in records if row["status"] == "INVALID"})
        },
        "short_axis_px": stats(row["short_axis_px"] for row in records),
        "mark_frame": mark_index,
        "mark_elapsed_s": records[mark_index]["elapsed_ns"] / 1e9,
        "mark_residual": {
            "user_cx": float(mark_ellipse[0]), "mapped_cx": mark_record["cx"],
            "dx": mark_record["cx"] - float(mark_ellipse[0]),
            "user_cy": float(mark_ellipse[1]), "mapped_cy": mark_record["cy"],
            "dy": mark_record["cy"] - float(mark_ellipse[1]),
            "user_a": float(mark_ellipse[2]), "mapped_a": mark_record["a"],
            "user_b": float(mark_ellipse[3]), "mapped_b": mark_record["b"],
            "user_bottom": float(mark_ellipse[1] + mark_ellipse[3]),
            "mapped_bottom": mark_record["cy"] + mark_record["b"],
        },
        "center_jump_px": stats(row["center_jump_px"] for row in records),
    }
    (DATA / "summary_relabelled.json").write_text(json.dumps(summary, indent=2) + "\n")

    if "mark" in frames:
        frame = frames["mark"].copy()
        if OLD.exists():
            with OLD.open(newline="") as stream:
                old_records = list(csv.DictReader(stream))
            if mark_index < len(old_records):
                old_ellipse = np.array([
                    float(old_records[mark_index]["cx"]),
                    float(old_records[mark_index]["cy"]),
                    float(old_records[mark_index]["a"]),
                    float(old_records[mark_index]["b"]),
                    float(old_records[mark_index]["angle_rad"]),
                ])
                cv2.ellipse(frame, ((old_ellipse[0], old_ellipse[1]),
                                    (2 * old_ellipse[2], 2 * old_ellipse[3]),
                                    np.degrees(old_ellipse[4])), (0, 165, 255), 1)
        cv2.ellipse(frame, ((mark_record["cx"], mark_record["cy"]),
                            (2 * mark_record["a"], 2 * mark_record["b"]),
                            np.degrees(mark_record["angle_rad"])), (0, 255, 0), 1)
        cv2.ellipse(frame, ((mark_ellipse[0], mark_ellipse[1]),
                            (2 * mark_ellipse[2], 2 * mark_ellipse[3]),
                            np.degrees(mark_ellipse[4])), (0, 0, 255), 1)
        cv2.putText(frame, "red user, green mapped near, orange old 640",
                    (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        cv2.imwrite(str(MARK.parent / "top_cut_15s_compare.jpg"),
                    cv2.resize(frame, (1280, 960), interpolation=cv2.INTER_NEAREST))

    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
