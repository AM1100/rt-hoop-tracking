#!/usr/bin/env python3
"""Recover the phone focal pair from the static rim seeds.

This is a one-off offline tool: the calibrated YAML is committed and the ROS
node loads it.  The static seeds, horizontal distances and height differences
come from ``assets/scenes.json``.
"""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "hoop_tracking"))

from hoop_tracking.calibration import _ellipse_residual, _look_at, _project_circle
from hoop_tracking.geometry import Camera


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--camera", default="config/phone_find_x9_pro_1920x1080.yaml")
    parser.add_argument("--output", default="config/phone_find_x9_pro_calibrated.yaml")
    args = parser.parse_args()

    scenes = json.loads((ROOT / "assets" / "scenes.json").read_text())
    nominal = Camera.load(ROOT / args.camera)
    samples = []
    for scene in scenes["scenes"]:
        if not scene.get("calibrate_pose") or "phone" not in scene.get("camera_config", ""):
            continue
        samples.append(
            (
                scene["id"],
                np.array(scene["seed_px"], dtype=float),
                np.array(
                    [
                        scene["tape_m"],
                        0.0,
                        scenes["rim_center_height_m"] - scene["camera_height_m"],
                    ],
                    dtype=float,
                ),
                scenes["rim_outer_diameter_m"] / 2.0,
            )
        )
    if len(samples) < 2:
        raise SystemExit("At least two phone scenes with calibrate_pose are required")

    bases = [_look_at(center) for _, _, center, _ in samples]

    def residual(parameters):
        fx, fy = parameters[0], parameters[1]
        values = []
        for index, (_, seed, center, radius) in enumerate(samples):
            rotation = (
                Rotation.from_rotvec(parameters[2 + 3 * index:5 + 3 * index]).as_matrix()
                @ bases[index]
            )
            ellipse = _project_circle(center, rotation, nominal, fx, fy, radius)
            values.extend(_ellipse_residual(ellipse, seed))
        return np.array(values)

    focal = float(nominal.k[0, 0])
    lower = np.array([0.5 * focal, 0.5 * focal] + [-0.7] * (3 * len(samples)))
    upper = np.array([2.6 * focal, 2.6 * focal] + [0.7] * (3 * len(samples)))
    best = None
    for first, second in (
        (focal, focal),
        (1.35 * focal, 1.81 * focal),
        (1.35 * focal, 1.35 * focal),
        (1.5 * focal, 2.0 * focal),
    ):
        initial = np.array([first, second] + [0.0] * (3 * len(samples)))
        result = least_squares(residual, initial, bounds=(lower, upper), max_nfev=500)
        if best is None or result.cost < best.cost:
            best = result
    fx, fy = (float(value) for value in best.x[:2])
    print(f"focal pair: fx={fx:.3f} fy={fy:.3f} ratio={fy / fx:.4f}")
    print(f"residual: {np.sqrt(best.cost / (5 * len(samples))):.3f} px")

    data = yaml.safe_load((ROOT / args.camera).read_text())
    matrix = data["camera_matrix"]["data"]
    matrix[0] = fx
    matrix[4] = fy
    projection = data["projection_matrix"]["data"]
    projection[0] = fx
    projection[5] = fy
    data["camera_name"] = "phone_find_x9_pro_calibrated"
    (ROOT / args.output).write_text(yaml.safe_dump(data, sort_keys=False))
    poses = {}
    for index, (scene_id, _, _, _) in enumerate(samples):
        rotation = (
            Rotation.from_rotvec(best.x[2 + 3 * index:5 + 3 * index]).as_matrix()
            @ bases[index]
        )
        up = rotation @ np.array([0.0, 0.0, 1.0])
        poses[scene_id] = [float(value) for value in up]
    (ROOT / "assets" / "calibrated_poses.json").write_text(
        json.dumps(poses, indent=2) + "\n"
    )
    print("gravity directions:", poses)
    print(f"wrote {ROOT / args.output}")


if __name__ == "__main__":
    main()
