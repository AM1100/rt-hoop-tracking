from dataclasses import dataclass
import math

import cv2
import numpy as np

from hoop_tracking.geometry import OPTICAL_TO_BASE, circle_poses, ellipse_samples, fit_ellipse


MINOR_MIN_PX = 40.0
FRAME_MARGIN_PX = 7
MIN_ARC_SECTORS = 9
MIN_EDGE_SAMPLES = 41
MAX_EDGE_RMSE_PX = 2.15
MAX_HEIGHT_RESIDUAL_M = 0.28


@dataclass
class Observation:
    reason: str
    ellipse: np.ndarray
    center: np.ndarray | None = None
    horizontal_range: float = math.nan
    arc_sectors: int = 0
    rmse: float = math.nan

    @property
    def status(self):
        return "MEASURED" if self.center is not None else "INVALID"


def _pixels(image, points):
    points = np.asarray(points, dtype=np.float32)
    return cv2.remap(image, points[..., 0], points[..., 1], cv2.INTER_LINEAR)


def _edge_observations(gray, ellipse):
    curve, normals = ellipse_samples(ellipse)
    offsets = np.arange(-4, 5)
    candidates = curve[:, None, :] + offsets[None, :, None] * normals[:, None, :]
    offset_normal = 1.15 * normals[:, None]
    contrast = _pixels(gray, candidates + offset_normal) - _pixels(gray, candidates - offset_normal)
    # The outer shoulder of this black rim tends to be brighter on its outside.
    pick = np.argmax(contrast - 2.9 * abs(offsets)[None, :], axis=1)
    indexes = np.arange(len(curve))
    return candidates[indexes, pick], contrast[indexes, pick]


def _angle_delta(angle):
    return (angle + np.pi / 2) % np.pi - np.pi / 2


def _near_prior(prior, fit):
    return (
        np.isfinite(fit).all()
        and np.linalg.norm(fit[:2] - prior[:2]) < 5
        and abs(_angle_delta(fit[4] - prior[4])) < 0.21
        and np.max(abs(fit[2:4] / prior[2:4] - 1)) < 0.18
    )


def _observe_edges(gray, prior):
    region = prior
    result = None
    for _ in range(2):
        points, contrast = _edge_observations(gray, region)
        strong = contrast >= 9
        if strong.sum() < 20:
            break
        try:
            fit = fit_ellipse(points[strong])
        except cv2.error:
            break
        if not _near_prior(prior, fit):
            break
        fit_curve, _ = ellipse_samples(fit)
        distances = np.linalg.norm(fit_curve[:, None, :] - points[None, :, :], axis=2).min(axis=0)
        inliers = strong & (distances < 2.6)
        count = int(inliers.sum())
        if count < 20:
            break
        sectors = int(np.count_nonzero(inliers.reshape(12, 8).sum(axis=1) >= 2))
        rmse = float(np.sqrt(np.mean(distances[inliers] ** 2)))
        result = fit, count, sectors, rmse
        region = fit
    return result


def _propagate(previous, current, seed):
    x, y, a, b, _ = seed
    mask = np.zeros(previous.shape, np.uint8)
    cv2.rectangle(mask, (int(x - a - 10), int(y - b - 9)), (int(x + a + 10), int(y + b + 18)), 255, -1)
    points = cv2.goodFeaturesToTrack(previous, maxCorners=90, qualityLevel=0.016, minDistance=5, mask=mask)
    if points is None or len(points) < 9:
        return None
    moved, forward, _ = cv2.calcOpticalFlowPyrLK(previous, current, points, None, winSize=(23, 23), maxLevel=3)
    if moved is None:
        return None
    returned, backward, _ = cv2.calcOpticalFlowPyrLK(current, previous, moved, None, winSize=(23, 23), maxLevel=3)
    if returned is None:
        return None
    reversible = (forward.ravel() != 0) & (backward.ravel() != 0)
    good = reversible & (np.linalg.norm((returned - points).reshape(-1, 2), axis=1) < 1)
    if good.sum() < 8:
        return None
    transform, inliers = cv2.estimateAffinePartial2D(
        points[good], moved[good], method=cv2.RANSAC, ransacReprojThreshold=1.7
    )
    if transform is None or inliers.sum() < 7:
        return None
    scale = np.linalg.norm(transform[:, 0])
    if not 0.85 <= scale <= 1.15:
        return None
    curve, _ = ellipse_samples(seed)
    moved_curve = cv2.transform(curve.reshape(-1, 1, 2), transform)
    return fit_ellipse(moved_curve)


class RimTracker:
    def __init__(self, camera, image_seed, radius, height_difference):
        self.camera = camera
        self.radius = radius
        self.height_difference = height_difference
        self.maps = cv2.initUndistortRectifyMap(
            camera.k, camera.d, None, camera.k, camera.size, cv2.CV_16SC2
        )
        pixels, _ = ellipse_samples(np.asarray(image_seed))
        undistorted = cv2.undistortPoints(pixels, camera.k, camera.d, P=camera.k)
        self.seed = fit_ellipse(undistorted)
        self.previous = None

    def update(self, image):
        if image.shape[:2][::-1] != self.camera.size:
            raise ValueError(f"Expected an image of size {self.camera.size}")
        frame = cv2.remap(image, *self.maps, cv2.INTER_LINEAR)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        locked = True
        if self.previous is not None:
            predicted = _propagate(self.previous, gray, self.seed)
            locked = predicted is not None
            if locked:
                self.seed = predicted
        self.previous = gray
        return frame, self._measure(gray, locked)

    def _measure(self, gray, locked):
        samples, _ = ellipse_samples(self.seed)
        if (samples.min(axis=0) < FRAME_MARGIN_PX).any() or (
            samples.max(axis=0) >= np.asarray(self.camera.size) - FRAME_MARGIN_PX
        ).any():
            return Observation("RIM_AT_IMAGE_EDGE", self.seed)
        if 2 * self.seed[3] < MINOR_MIN_PX:
            return Observation("RIM_TOO_SMALL", self.seed)
        if not locked:
            return Observation("TRACK_LOST", self.seed)

        smooth = cv2.GaussianBlur(gray.astype(np.float32), (3, 3), 0.65)
        measurement = _observe_edges(smooth, self.seed)
        if measurement is None:
            return Observation("ARC_FIT_FAILED", self.seed)
        ellipse, count, sectors, rmse = measurement
        observation = Observation("ARC_SUPPORT_LOW", ellipse, arc_sectors=sectors, rmse=rmse)
        if sectors < MIN_ARC_SECTORS or count < MIN_EDGE_SAMPLES or rmse > MAX_EDGE_RMSE_PX:
            return observation

        result = min(
            circle_poses(ellipse, self.camera.k, self.radius),
            key=lambda pose: abs(pose[1] - self.height_difference),
            default=None,
        )
        if result is None or abs(result[1] - self.height_difference) > MAX_HEIGHT_RESIDUAL_M:
            observation.reason = "HEIGHT_INCONSISTENT"
            return observation

        center, _ = result
        distance_squared = float(center @ center) - self.height_difference**2
        if distance_squared <= 0:
            observation.reason = "HEIGHT_INCONSISTENT"
            return observation
        observation.center = OPTICAL_TO_BASE @ center
        observation.horizontal_range = math.sqrt(distance_squared)
        observation.reason = "ARC_AND_SCALE_OK"
        delta = ellipse - self.seed
        delta[4] = _angle_delta(delta[4])
        self.seed = self.seed + 0.18 * delta
        return observation
