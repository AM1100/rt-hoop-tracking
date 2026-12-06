from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
import yaml


# Optical x right, y down, z forward. Body x forward, y left, z up
# relative to the handheld camera housing.
OPTICAL_TO_BASE = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
OPTICAL_ROTATION_XYZW = (-0.5, 0.5, -0.5, 0.5)
ANGLES = np.linspace(0, 2 * np.pi, 96, endpoint=False)
UNIT_CIRCLE = np.column_stack((np.cos(ANGLES), np.sin(ANGLES)))


@dataclass(frozen=True)
class Camera:
    size: tuple[int, int]
    k: np.ndarray
    d: np.ndarray

    @classmethod
    def load(cls, path: Path):
        data = yaml.safe_load(path.read_text())
        return cls(
            (data["image_width"], data["image_height"]),
            np.array(data["camera_matrix"]["data"]).reshape(3, 3),
            np.array(data["distortion_coefficients"]["data"]),
        )


def fit_ellipse(points):
    """Return cx, cy, semimajor, semiminor and major-axis angle in radians."""
    (x, y), (width, height), degrees = cv2.fitEllipse(np.asarray(points, dtype=np.float32))
    if width < height:
        width, height = height, width
        degrees += 90
    theta = (np.deg2rad(degrees) + np.pi / 2) % np.pi - np.pi / 2
    return np.array([x, y, width / 2, height / 2, theta])


def ellipse_samples(ellipse):
    """Evenly spaced parameter angles and unit outward normals in image space."""
    x, y, a, b, angle = ellipse
    rotation = np.array([[np.cos(angle), np.sin(angle)], [-np.sin(angle), np.cos(angle)]])
    samples = (UNIT_CIRCLE * [a, b]) @ rotation + [x, y]
    normals = (UNIT_CIRCLE / [a, b]) @ rotation
    return samples, normals / np.linalg.norm(normals, axis=1, keepdims=True)


def circle_poses(ellipse, k, radius):
    """Recover the two positive-depth circle sections of the calibrated cone."""
    x, y, a, b, angle = ellipse
    rotation = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
    quadratic = rotation @ np.diag([1 / a**2, 1 / b**2]) @ rotation.T
    xy = np.array([x, y])
    conic = np.empty((3, 3))
    conic[:2, :2] = quadratic
    conic[:2, 2] = conic[2, :2] = -quadratic @ xy
    conic[2, 2] = xy @ quadratic @ xy - 1

    cone = k.T @ conic @ k
    (negative, middle, major), basis = np.linalg.eigh(cone)
    if not negative < 0 < middle <= major:
        return
    for sign in (1, -1):
        # In the plane normal to n, the quadratic form is middle * I.
        # A centred circular section also requires Q @ centre parallel to n.
        n = (
            sign * np.sqrt((major - middle) / (major - negative)) * basis[:, 2]
            + np.sqrt((middle - negative) / (major - negative)) * basis[:, 0]
        )
        if n[1] > 0:
            n = -n
        ray = np.linalg.solve(cone, n)
        factor = n @ ray
        if factor >= 0:
            continue
        center = radius * np.sqrt(-middle / factor) * ray
        if center[2] < 0:
            center = -center
        yield center, float(n @ center)
