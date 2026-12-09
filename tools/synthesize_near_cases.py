#!/usr/bin/env python3
"""Replay the near clip under synthetic far and top-cut conditions.

The bundled ``far`` clip fails the resolution gate at a 110 px short axis and
the bundled ``clipped`` clip is unmeasurable by design.  This tool derives both
conditions from the well-tracked ``near`` clip so the same ``RimTracker`` can be
exercised without changing lens, exposure or scene content.

``near_as_far``
    The near frame is scaled about the principal point by
    ``near_tape / far_tape`` (1.5 m / 3.4 m) and composited on the original
    1920x1080 canvas.  The phone intrinsics are unchanged, so the fitted circle
    lands at 3.4 m; the far pose prior (camera height 0.47 m) selects the
    physical section.

``near_top_cut``
    The near frame is centre-cropped to 1440x1080, resized to 640x480 with one
    uniform scale, then shifted up until the rim crosses the top edge.  The
    camera matrix and seed use the same crop, scale and shift, so the initial
    ellipse lands on the rim instead of the old anisotropic-resize bug.  The
    production tracker still refuses every frame with
    ``RIM_AT_IMAGE_EDGE`` because the upper arc is outside the frame.

Videos use the same 1280x720 panel as ``replay.py`` and are written to
``runs/near_as_far.mp4`` and ``runs/near_top_cut.mp4``.  Per-frame records and
a combined summary go to ``runs/synthetic_near/``.
"""
import csv
from collections import Counter
from dataclasses import dataclass
import json
import math
from pathlib import Path
import shutil
import subprocess

import cv2
import numpy as np

from hoop_tracking.detector import RimTracker
from hoop_tracking.geometry import Camera, ellipse_samples, fit_ellipse
from hoop_tracking.panel import SIZE, render

ROOT = Path(__file__).resolve().parents[1]
ASSETS = ROOT / "assets"
RUNS = ROOT / "runs"
DATA = RUNS / "synthetic_near"
SHIFT_PX = 73
CROP_X = 240
CROP_WIDTH = 1440
CROP_HEIGHT = 1080
OUT_WIDTH = 640
OUT_HEIGHT = 480
TOP_SCALE = OUT_WIDTH / CROP_WIDTH
COLUMNS = (
    "stamp_ns", "elapsed_ns", "status", "reason",
    "cx", "cy", "a", "b", "angle_rad", "short_axis_px",
    "arc_sectors", "rmse_px", "horizontal_range_m",
    "visible_fraction", "top_cut_px", "x", "y", "z",
)


@dataclass(frozen=True)
class Sample:
    stamp_ns: int
    elapsed_ns: int


def near_frames():
    capture = cv2.VideoCapture(str(ASSETS / "near.mp4"))
    if not capture.isOpened():
        raise OSError("Cannot open assets/near.mp4")
    try:
        with (ASSETS / "near.csv").open(newline="") as stream:
            for row in csv.DictReader(stream):
                ok, bgr = capture.read()
                if not ok:
                    raise ValueError("assets/near.mp4 ended before its timestamp table")
                yield int(row["stamp_ns"]), int(row["elapsed_ns"]), bgr
        if capture.grab():
            raise ValueError("assets/near.mp4 has more frames than near.csv")
    finally:
        capture.release()


def scaled_frame(frame, scale, cx, cy):
    """Scale about the principal point and composite on the same canvas."""
    height, width = frame.shape[:2]
    new_width = max(1, int(round(width * scale)))
    new_height = max(1, int(round(height * scale)))
    small = cv2.resize(frame, (new_width, new_height), interpolation=cv2.INTER_AREA)
    canvas = np.zeros_like(frame)
    offset_x = int(round(cx * (1.0 - new_width / width)))
    offset_y = int(round(cy * (1.0 - new_height / height)))
    canvas[offset_y:offset_y + new_height, offset_x:offset_x + new_width] = small
    return canvas, offset_x, new_width / width, offset_y, new_height / height


def top_cut_frame(frame, shift):
    crop = frame[:CROP_HEIGHT, CROP_X:CROP_X + CROP_WIDTH]
    small = cv2.resize(crop, (OUT_WIDTH, OUT_HEIGHT), interpolation=cv2.INTER_AREA)
    canvas = np.zeros((OUT_HEIGHT, OUT_WIDTH, 3), np.uint8)
    canvas[:OUT_HEIGHT - shift] = small[shift:]
    return canvas


def affine_ellipse(ellipse, sx, sy, ox, oy):
    samples, _ = ellipse_samples(ellipse)
    moved = samples * np.array([sx, sy]) + np.array([ox, oy])
    return fit_ellipse(moved)


def top_cut_camera(camera, shift):
    k = camera.k.copy()
    k[0, 0] *= TOP_SCALE
    k[0, 1] *= TOP_SCALE
    k[1, 0] *= TOP_SCALE
    k[1, 1] *= TOP_SCALE
    k[0, 2] = (camera.k[0, 2] - CROP_X) * TOP_SCALE
    k[1, 2] = camera.k[1, 2] * TOP_SCALE - shift
    return Camera((OUT_WIDTH, OUT_HEIGHT), k, camera.d.copy())


def open_video(path):
    ffmpeg = shutil.which("ffmpeg")
    if ffmpeg is None:
        raise RuntimeError("ffmpeg is required to write the replay video")
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists():
        path.unlink()
    return subprocess.Popen(
        [
            ffmpeg, "-hide_banner", "-loglevel", "error", "-y",
            "-f", "rawvideo", "-pixel_format", "bgr24",
            "-video_size", f"{SIZE[0]}x{SIZE[1]}",
            "-framerate", "12", "-i", "pipe:0",
            "-an", "-c:v", "libx264", "-preset", "veryfast", "-threads", "4",
            "-crf", "19", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
            str(path),
        ],
        stdin=subprocess.PIPE,
    )


def record(sample, observation, seed, size):
    ellipse = observation.ellipse
    samples, _ = ellipse_samples(seed)
    inside = (
        (samples[:, 0] >= 0) & (samples[:, 0] < size[0])
        & (samples[:, 1] >= 0) & (samples[:, 1] < size[1])
    )
    position = observation.center
    return {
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
        "visible_fraction": float(inside.mean()),
        "top_cut_px": max(0.0, -float(samples[:, 1].min())),
        "x": None if position is None else float(position[0]),
        "y": None if position is None else float(position[1]),
        "z": None if position is None else float(position[2]),
    }


def replay(scene, camera, seed, frames, video_path):
    config = json.loads((ASSETS / "scenes.json").read_text())
    tracker = RimTracker(
        camera, seed, config["rim_outer_diameter_m"] / 2,
        config["rim_center_height_m"] - scene["camera_height_m"],
        horizontal_distance=scene["tape_m"], calibrate_pose=True,
        up_camera=scene["up_camera"],
    )
    camera = tracker.camera
    video = open_video(video_path)
    rows = []
    previous = None
    statistics = Counter()
    try:
        for sample, frame in frames:
            dt = 1.0 / 12.0 if previous is None else (sample.elapsed_ns - previous) / 1e9
            previous = sample.elapsed_ns
            calibrated, observation = tracker.update(frame, dt=dt)
            statistics[observation.status] += 1
            rows.append(record(sample, observation, tracker.seed, camera.size))
            panel = render(calibrated, scene, sample, observation, camera)
            video.stdin.write(memoryview(panel))
    finally:
        video.stdin.close()
        if video.wait() != 0:
            raise RuntimeError(f"FFmpeg failed to write {video_path}")
    print(f"{scene['id']}: MEASURED={statistics['MEASURED']} INVALID={statistics['INVALID']}")
    return rows


def stats(values):
    values = [value for value in values if value is not None and math.isfinite(value)]
    if not values:
        return None
    array = np.asarray(values, dtype=float)
    return {
        "min": float(array.min()),
        "median": float(np.median(array)),
        "max": float(array.max()),
    }


def summarise(name, title, rows, extra):
    states = Counter(row["status"] for row in rows)
    reasons = Counter(row["reason"] for row in rows if row["status"] == "INVALID")
    measured = [row for row in rows if row["status"] == "MEASURED"]
    return {
        "scene": name,
        "title": title,
        "frames": len(rows),
        "duration_s": rows[-1]["elapsed_ns"] / 1e9,
        "measured": states.get("MEASURED", 0),
        "invalid": states.get("INVALID", 0),
        "invalid_reasons": dict(reasons),
        "horizontal_range_m": stats(row["horizontal_range_m"] for row in measured),
        "short_axis_px": stats(row["short_axis_px"] for row in rows),
        "top_cut_px": stats(row["top_cut_px"] for row in rows),
        "visible_fraction": stats(row["visible_fraction"] for row in rows),
        **extra,
    }


def write_rows(path, rows):
    with path.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(COLUMNS)
        for row in rows:
            writer.writerow([
                "" if row[column] is None or (
                    isinstance(row[column], float) and not math.isfinite(row[column])
                ) else row[column]
                for column in COLUMNS
            ])


def main():
    config = json.loads((ASSETS / "scenes.json").read_text())
    poses = json.loads((ASSETS / "calibrated_poses.json").read_text())
    near = next(scene for scene in config["scenes"] if scene["id"] == "near")
    far = next(scene for scene in config["scenes"] if scene["id"] == "far")
    phone = Camera.load(ROOT / "config" / near["camera_config"])
    near_seed = np.asarray(near["seed_px"], dtype=float)
    scale = near["tape_m"] / far["tape_m"]
    principal_x, principal_y = phone.k[0, 2], phone.k[1, 2]

    first = next(near_frames())
    first_frame = first[2]
    _, offset_x, scale_x, offset_y, scale_y = scaled_frame(
        first_frame, scale, principal_x, principal_y
    )
    far_seed = affine_ellipse(near_seed, scale_x, scale_y, offset_x, offset_y)

    cut_camera = top_cut_camera(phone, SHIFT_PX)
    cut_seed = affine_ellipse(
        near_seed, TOP_SCALE, TOP_SCALE, -CROP_X * TOP_SCALE, -SHIFT_PX
    )

    def far_frames():
        for stamp, elapsed, bgr in near_frames():
            frame, _, _, _, _ = scaled_frame(bgr, scale, principal_x, principal_y)
            yield Sample(stamp, elapsed), frame

    def cut_frames():
        for stamp, elapsed, bgr in near_frames():
            yield Sample(stamp, elapsed), top_cut_frame(bgr, SHIFT_PX)

    far_scene = {
        "id": "near_as_far",
        "title": "Phone 1080p near / scaled to 3.4 m (synthetic far)",
        "camera_height_m": far["camera_height_m"],
        "tape_m": far["tape_m"],
        "up_camera": poses["far"],
    }
    far_rows = replay(far_scene, phone, far_seed, far_frames(), RUNS / "near_as_far.mp4")

    cut_scene = {
        "id": "near_top_cut",
        "title": "Phone 1080p near / rim cut at top (synthetic interference)",
        "camera_height_m": near["camera_height_m"],
        "tape_m": near["tape_m"],
        "up_camera": poses["near"],
    }
    cut_rows = replay(cut_scene, cut_camera, cut_seed, cut_frames(), RUNS / "near_top_cut.mp4")

    DATA.mkdir(parents=True, exist_ok=True)
    write_rows(DATA / "observations_near_as_far.csv", far_rows)
    write_rows(DATA / "observations_near_top_cut.csv", cut_rows)
    summary = {
        "near_as_far": summarise(
            "near_as_far",
            "Phone 1080p near / scaled to 3.4 m (synthetic far)",
            far_rows,
            {"source": "assets/near.mp4", "scale": scale,
             "tape_m": far["tape_m"], "camera_height_m": far["camera_height_m"]},
        ),
        "near_top_cut": summarise(
            "near_top_cut",
            "Phone 1080p near / rim cut at top (synthetic interference)",
            cut_rows,
            {"source": "assets/near.mp4", "shift_px": SHIFT_PX,
             "output_size": [640, 480],
             "tape_m": near["tape_m"], "camera_height_m": near["camera_height_m"]},
        ),
    }
    (DATA / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
