#!/usr/bin/env python3
"""Build the 1-2 minute submission demo from the generated replay videos.

Inputs (regenerate with replay.sh and the tools in this directory):
    runs/phone_demo_annotated.mp4   near 198, real far 194, real clipped 264
    runs/near_as_far.mp4            synthetic far from near, 198
    runs/near_top_cut_relabelled.mp4 top-cut re-labelled from the 15 s mark, 198

Output:
    media/demo.mp4                  1280x720, 12 fps, about 1 min 42 s
    media/demo_poster.jpg           first near frame
"""
import json
from pathlib import Path
import shutil
import subprocess

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
RUNS = ROOT / "runs"
MEDIA = ROOT / "media"
PHONE = RUNS / "phone_demo_annotated.mp4"
NEAR_AS_FAR = RUNS / "near_as_far.mp4"
RELABEL = RUNS / "near_top_cut_relabelled.mp4"
OUTPUT = MEDIA / "demo.mp4"
POSTER = MEDIA / "demo_poster.jpg"
FPS = 12
CARD_FRAMES = 2 * FPS
WIDTH, HEIGHT = 1280, 720
BACKGROUND = (26, 22, 19)
WHITE = (243, 243, 237)
MUTED = (174, 163, 151)
GREEN = (134, 217, 88)
ORANGE = (98, 157, 252)


def card(title, lines, accent=GREEN):
    canvas = np.full((HEIGHT, WIDTH, 3), BACKGROUND, np.uint8)
    cv2.rectangle(canvas, (80, 210), (86, 470), accent, -1)
    cv2.putText(canvas, title, (120, 270), cv2.FONT_HERSHEY_SIMPLEX,
                1.35, WHITE, 2, cv2.LINE_AA)
    for index, line in enumerate(lines):
        color = WHITE if index == 0 else MUTED
        cv2.putText(canvas, line, (120, 345 + 48 * index),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.82, color, 1, cv2.LINE_AA)
    cv2.putText(canvas, "ROS 2 replay  /  base_link  /  MEASURED vs INVALID",
                (80, 650), cv2.FONT_HERSHEY_SIMPLEX, 0.55, MUTED, 1, cv2.LINE_AA)
    return canvas


def open_video(path):
    ffmpeg = shutil.which("ffmpeg")
    if ffmpeg is None:
        raise RuntimeError("ffmpeg is required to build the demo")
    MEDIA.mkdir(parents=True, exist_ok=True)
    if path.exists():
        path.unlink()
    return subprocess.Popen(
        [
            ffmpeg, "-hide_banner", "-loglevel", "error", "-y",
            "-f", "rawvideo", "-pixel_format", "bgr24",
            "-video_size", f"{WIDTH}x{HEIGHT}", "-framerate", str(FPS),
            "-i", "pipe:0", "-an", "-c:v", "libx264", "-preset", "veryfast",
            "-threads", "4", "-crf", "20", "-pix_fmt", "yuv420p",
            "-movflags", "+faststart", str(path),
        ],
        stdin=subprocess.PIPE,
    )


def source_frames(path, start, count):
    capture = cv2.VideoCapture(str(path))
    if not capture.isOpened():
        raise OSError(f"Cannot open {path}")
    capture.set(cv2.CAP_PROP_POS_FRAMES, start)
    try:
        for _ in range(count):
            ok, frame = capture.read()
            if not ok:
                raise ValueError(f"{path} ended before frame {start + count}")
            yield frame
    finally:
        capture.release()


def main():
    for path in (PHONE, NEAR_AS_FAR, RELABEL):
        if not path.exists():
            raise FileNotFoundError(
                f"Missing {path}; run replay.sh and tools/synthesize_near_cases.py "
                "and tools/relabel_top_cut.py first"
            )

    video = open_video(OUTPUT)
    total = 0
    poster = None

    def write(frame):
        nonlocal total
        if frame.shape[1] != WIDTH or frame.shape[0] != HEIGHT:
            frame = cv2.resize(frame, (WIDTH, HEIGHT), interpolation=cv2.INTER_AREA)
        video.stdin.write(memoryview(np.ascontiguousarray(frame)))
        total += 1

    def show_card(title, lines, accent=GREEN):
        frame = card(title, lines, accent)
        for _ in range(CARD_FRAMES):
            write(frame)

    try:
        show_card(
            "Basketball rim 3D tracking",
            ["ROS 2 replay: full rim, far boundary, top-edge interference",
             "Position is published in base_link with the source stamp."],
        )
        for index, frame in enumerate(source_frames(PHONE, 0, 198)):
            if index == 0:
                poster = frame.copy()
            write(frame)
        show_card(
            "1. Near: 1.5 m, full rim",
            ["MEASURED every frame; first 5 s median range 1.50 m",
             "Hand-held lateral motion, backboard stripes in view."],
        )
        for frame in source_frames(PHONE, 198, 194):
            write(frame)
        show_card(
            "2. Real far: 3.4 m, 110 px short axis",
            ["INVALID / RIM_TOO_SMALL",
             "Below the 120 px short-axis limit at 1080p."],
            ORANGE,
        )
        for frame in source_frames(NEAR_AS_FAR, 0, 198):
            write(frame)
        show_card(
            "3. Controlled far check from near",
            ["Near scaled to 3.4 m: 127 px short axis -> MEASURED",
             "Synthetic check; not real 3.4 m footage."],
        )
        for frame in source_frames(PHONE, 392, 264):
            write(frame)
        show_card(
            "4. Chosen hard condition: rim cut at top",
            ["Upper arc outside the frame -> INVALID / RIM_AT_IMAGE_EDGE",
             "264 real frames; visible sector support stays below 9/12."],
            ORANGE,
        )
        for frame in source_frames(RELABEL, 0, 198):
            write(frame)
        show_card(
            "5. Top-cut re-labelled from a 15 s mark",
            ["Ellipse follows the visible rim; status remains INVALID",
             "The upper arc is unobservable, so no 3D position is published."],
            ORANGE,
        )
        show_card(
            "MEASURED only when the full rim is observable",
            ["Otherwise the node publishes INVALID and NaN coordinates.",
             "See README for replay, measurements and verification."],
        )
    finally:
        video.stdin.close()
        if video.wait() != 0:
            raise RuntimeError("FFmpeg failed to build media/demo.mp4")

    if poster is not None:
        cv2.imwrite(str(POSTER), poster)
    print(json.dumps({
        "video": str(OUTPUT),
        "frames": total,
        "duration_s": total / FPS,
        "poster": str(POSTER) if poster is not None else None,
    }, indent=2))


if __name__ == "__main__":
    main()
