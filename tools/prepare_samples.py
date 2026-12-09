#!/usr/bin/env python3
"""Build the masked 640x480 RGB review clips from the lab Astra MCAP captures.

Phone near/far scenes are 1920x1080 video samples and have no matching MCAP;
they are skipped here.
"""
import argparse
import csv
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / "src" / "hoop_tracking"))

from hoop_tracking.sources import bag_frames


def export(scene, settings, source, destination):
    name = scene["id"]
    frames = bag_frames(source / scene["bag"], settings["image_topic"], settings["fps"], scene["keep_rows"])
    paths = [destination / f"{name}.{extension}" for extension in ("mp4", "csv")]
    if any(path.exists() for path in paths):
        raise FileExistsError(f"Choose an empty output directory for {name}")
    with TemporaryDirectory(dir=destination) as temp:
        mp4, index = [Path(temp) / path.name for path in paths]
        video = subprocess.Popen(
            [
                "ffmpeg", "-hide_banner", "-loglevel", "error", "-f", "rawvideo", "-pixel_format",
                "bgr24", "-video_size", "640x480", "-framerate", str(settings["fps"]), "-i", "pipe:0",
                "-an", "-c:v", "libx264", "-preset", "fast", "-threads", "4",
                "-crf", "16", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(mp4),
            ],
            stdin=subprocess.PIPE,
        )
        with video, index.open("w", newline="") as output:
            writer = csv.writer(output)
            writer.writerow(["stamp_ns", "elapsed_ns"])
            count = 0
            for frame in frames:
                if frame.bgr.shape != (480, 640, 3):
                    raise ValueError("Expected a 640x480 Astra frame")
                video.stdin.write(memoryview(frame.bgr))
                writer.writerow([frame.stamp_ns, frame.elapsed_ns])
                count += 1
            video.stdin.close()
            if video.wait() != 0 or count == 0:
                raise RuntimeError(f"Encoding failed for {name}")
        mp4.rename(paths[0])
        index.rename(paths[1])
    print(f"{name}: {count} frames")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag_root", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    settings = json.loads((root / "assets" / "scenes.json").read_text())
    for scene in settings["scenes"]:
        if "phone" in scene.get("camera_config", ""):
            print(f"{scene['id']}: skipped (phone video is not an MCAP scene)")
            continue
        export(scene, settings, args.bag_root, args.output)


if __name__ == "__main__":
    main()
