from dataclasses import dataclass
import math

import cv2
import numpy as np

from hoop_tracking.calibration import calibrate_pose_from_seed
from hoop_tracking.geometry import OPTICAL_TO_BASE, circle_poses, ellipse_samples, fit_ellipse


MINOR_MIN_PX = 40.0
FRAME_MARGIN_PX = 7
MIN_ARC_SECTORS = 9
MIN_EDGE_SAMPLES = 41
MAX_EDGE_RMSE_PX = 2.15
MAX_HEIGHT_RESIDUAL_M = 0.28
Q_TOLERANCE = 0.18
ASPECT_TOLERANCE = 0.10
MIN_INNER_EDGE_SAMPLES = 25
MIN_INNER_ARC_SECTORS = 6
MAX_POSITION_JUMP_M = 0.35
SIZE_PRIOR_WEIGHT = 3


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


def _edge_observations(gray, ellipse, scale=1.0):
    curve, normals = ellipse_samples(ellipse)
    radius = max(4, int(round(3.5 * scale)))
    offsets = np.arange(-radius, radius + 1)
    candidates = curve[:, None, :] + offsets[None, :, None] * normals[:, None, :]
    offset_normal = (1.15 * min(scale, 2.0)) * normals[:, None]
    outside = _pixels(gray, candidates + offset_normal)
    inside = _pixels(gray, candidates - offset_normal)
    contrast = outside - inside
    # The outer shoulder of this black rim tends to be brighter on its outside and dark on its inside.
    score = contrast - (2.9 / math.sqrt(scale)) * abs(offsets)[None, :]
    if scale > 1.5:
        score = np.where(inside <= 115.0, score, -1e6)
    pick = np.argmax(score, axis=1)
    indexes = np.arange(len(curve))
    return candidates[indexes, pick], contrast[indexes, pick], inside[indexes, pick]


def _angle_delta(angle):
    return (angle + np.pi / 2) % np.pi - np.pi / 2


def _near_prior(prior, fit, scale=1.0):
    max_scale_delta = 0.08 if scale > 1.5 else 0.18
    return (
        np.isfinite(fit).all()
        and np.linalg.norm(fit[:2] - prior[:2]) < 6 * scale
        and abs(_angle_delta(fit[4] - prior[4])) < 0.18
        and np.max(abs(fit[2:4] / prior[2:4] - 1)) < max_scale_delta
    )


def _fit_ellipse_robust(points, prior, scale=1.0):
    if scale <= 1.5 or len(points) < 12:
        fit = fit_ellipse(points)
        return fit if _near_prior(prior, fit, scale=scale) else None
    rng = np.random.default_rng(0)
    thresh = 2.4 * scale
    best_fit = None
    best_inliers = -1
    best_err = float("inf")
    # Candidate 0: all points
    candidates = [points]
    n = len(points)
    sample_k = min(8, n)
    for _ in range(30):
        idx = rng.choice(n, size=sample_k, replace=False)
        candidates.append(points[idx])
    for subset in candidates:
        try:
            fit = fit_ellipse(subset)
        except cv2.error:
            continue
        if not _near_prior(prior, fit, scale=scale):
            continue
        curve, _ = ellipse_samples(fit)
        dists = np.linalg.norm(curve[:, None, :] - points[None, :, :], axis=2).min(axis=0)
        inliers = dists < thresh
        cnt = int(inliers.sum())
        err = float(np.mean(dists[inliers])) if cnt > 0 else float("inf")
        if cnt > best_inliers or (cnt == best_inliers and err < best_err):
            best_inliers = cnt
            best_err = err
            best_fit = fit
    if best_fit is None or best_inliers < 20:
        return None
    curve, _ = ellipse_samples(best_fit)
    dists = np.linalg.norm(curve[:, None, :] - points[None, :, :], axis=2).min(axis=0)
    inliers = dists < thresh
    try:
        refit = fit_ellipse(points[inliers])
        if _near_prior(prior, refit, scale=scale):
            return refit
    except cv2.error:
        pass
    return best_fit


def _observe_edges(gray, prior, scale=1.0, reference=None, prior_weight=0):
    region = prior
    result = None
    for _ in range(3):
        points, contrast, inside = _edge_observations(gray, region, scale=scale)
        strong = contrast >= 9
        if scale > 1.5:
            strong = strong & (inside <= 115.0)
        if strong.sum() < 20:
            break
        fit_points = points[strong]
        if scale > 1.5:
            # The right-hand arc is less often contaminated by the backboard frame.
            right = fit_points[:, 0] > prior[0]
            fit_points = np.concatenate((fit_points, fit_points[right]), axis=0)
        if reference is not None and prior_weight > 0:
            # The rim silhouette stays close to the calibrated size; anchor it
            # so lower-left backboard/net edges cannot inflate the ellipse.
            curve, _ = ellipse_samples(reference)
            fit_points = np.concatenate(
                (fit_points, np.tile(curve, (int(prior_weight), 1))), axis=0
            )
        try:
            fit = _fit_ellipse_robust(fit_points, prior, scale=scale)
        except cv2.error:
            break
        if fit is None:
            break
        fit_curve, _ = ellipse_samples(fit)
        distances = np.linalg.norm(fit_curve[:, None, :] - points[None, :, :], axis=2).min(axis=0)
        inliers = strong & (distances < 2.4 * scale)
        count = int(inliers.sum())
        if count < 20:
            break
        sectors = int(np.count_nonzero(inliers.reshape(12, 8).sum(axis=1) >= 2))
        rmse = float(np.sqrt(np.mean(distances[inliers] ** 2)))
        result = fit, count, sectors, rmse
        region = fit
    return result


def _propagate(previous, current, seed, scale=1.0):
    x, y, a, b, angle = seed
    mask = np.zeros(previous.shape, np.uint8)
    if scale > 1.5:
        # Track features on the rim ring itself to avoid parallax lag from the backboard behind it.
        ring_thickness = max(18, int(round(14 * scale)))
        cv2.ellipse(
            mask,
            ((float(x), float(y)), (float(2 * a), float(2 * b)), float(np.degrees(angle))),
            255,
            ring_thickness,
        )
    else:
        cv2.rectangle(mask, (int(x - a - 10), int(y - b - 9)), (int(x + a + 10), int(y + b + 18)), 255, -1)
    points = cv2.goodFeaturesToTrack(
        previous, maxCorners=120 if scale > 1.5 else 90, qualityLevel=0.014, minDistance=max(5, int(round(4 * scale))), mask=mask
    )
    if points is None or len(points) < 9:
        return None
    win = (31, 31) if scale > 1.5 else (23, 23)
    levels = 4 if scale > 1.5 else 3
    moved, forward, _ = cv2.calcOpticalFlowPyrLK(previous, current, points, None, winSize=win, maxLevel=levels)
    if moved is None:
        return None
    returned, backward, _ = cv2.calcOpticalFlowPyrLK(current, previous, moved, None, winSize=win, maxLevel=levels)
    if returned is None:
        return None
    reversible = (forward.ravel() != 0) & (backward.ravel() != 0)
    good = reversible & (np.linalg.norm((returned - points).reshape(-1, 2), axis=1) < 1.0 * scale)
    if good.sum() < 8:
        return None
    if scale > 1.5:
        flow = (moved[good] - points[good]).reshape(-1, 2)
        dx, dy = np.median(flow, axis=0)
        moved_seed = seed.copy()
        moved_seed[0] += float(dx)
        moved_seed[1] += float(dy)
        return moved_seed
    transform, inliers = cv2.estimateAffinePartial2D(
        points[good], moved[good], method=cv2.RANSAC, ransacReprojThreshold=1.7 * scale
    )
    if transform is None or inliers.sum() < 7:
        return None
    scale_est = np.linalg.norm(transform[:, 0])
    if not 0.85 <= scale_est <= 1.15:
        return None
    curve, _ = ellipse_samples(seed)
    moved_curve = cv2.transform(curve.reshape(-1, 1, 2), transform)
    return fit_ellipse(moved_curve)


class RimTracker:
    def __init__(self, camera, image_seed, radius, height_difference,
                 horizontal_distance=None, calibrate_pose=False, up_camera=None):
        self.camera = camera
        self.scale = camera.size[0] / 640.0
        self.radius = radius
        self.height_difference = height_difference
        self.maps = cv2.initUndistortRectifyMap(
            camera.k, camera.d, None, camera.k, camera.size, cv2.CV_16SC2
        )
        pixels, _ = ellipse_samples(np.asarray(image_seed))
        undistorted = cv2.undistortPoints(pixels, camera.k, camera.d, P=camera.k)
        self.seed = fit_ellipse(undistorted)
        self.up_camera = None
        self.calibration_residual = None
        if up_camera is not None:
            vector = np.asarray(up_camera, dtype=float)
            norm = float(np.linalg.norm(vector))
            if norm > 0.0:
                self.up_camera = vector / norm
        elif calibrate_pose and horizontal_distance is not None:
            _, up_camera, residual = calibrate_pose_from_seed(
                self.camera, self.seed, radius, horizontal_distance, height_difference
            )
            if up_camera is not None:
                self.up_camera = up_camera
                self.calibration_residual = residual
        self.seed_axes = (float(self.seed[2]), float(self.seed[3]))
        self.prior_weight = (
            SIZE_PRIOR_WEIGHT
            if self.scale > 1.5 and self.up_camera is not None
            else 0
        )
        self.range_scale = 1.0
        if self.up_camera is not None and horizontal_distance is not None:
            candidates = list(circle_poses(self.seed, self.camera.k, self.radius))
            if candidates:
                center = min(
                    candidates,
                    key=lambda pose: abs(float(pose[0] @ self.up_camera) - height_difference),
                )[0]
                horizontal = float(
                    np.linalg.norm((OPTICAL_TO_BASE @ center)[:2])
                )
                if horizontal > 0.0:
                    self.range_scale = float(horizontal_distance) / horizontal
        self.q_reference = self.seed[2] * self.seed[2] / self.seed[3]
        self.aspect_reference = self.seed[3] / self.seed[2]
        self.filtered_center = None
        self.center_velocity = np.zeros(3)
        self.previous = None

    def _height(self, pose):
        if self.up_camera is not None:
            return float(pose[0] @ self.up_camera)
        return float(pose[1])

    def update(self, image, dt=1.0 / 12.0):
        if image.shape[:2][::-1] != self.camera.size:
            raise ValueError(f"Expected an image of size {self.camera.size}")
        frame = cv2.remap(image, *self.maps, cv2.INTER_LINEAR)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        previous_seed = self.seed.copy()
        locked = True
        if self.previous is not None:
            predicted = _propagate(self.previous, gray, self.seed, scale=self.scale)
            locked = predicted is not None
            if locked:
                self.seed = predicted
        self.previous = gray
        observation = self._measure(gray, locked)
        if observation.center is not None and self.scale > 1.5:
            ellipse = observation.ellipse
            q = ellipse[2] * ellipse[2] / ellipse[3]
            aspect = ellipse[3] / ellipse[2]
            if (abs(q / self.q_reference - 1.0) > Q_TOLERANCE
                    or abs(aspect / self.aspect_reference - 1.0) > ASPECT_TOLERANCE):
                self.seed = previous_seed
                return frame, Observation(
                    "TRACK_INCONSISTENT", previous_seed,
                    arc_sectors=observation.arc_sectors, rmse=observation.rmse,
                )
        if observation.center is not None and self.up_camera is not None:
            dt = max(float(dt), 1e-3)
            measured = observation.center
            if self.filtered_center is None:
                self.filtered_center = measured.copy()
            else:
                predicted = self.filtered_center + self.center_velocity * dt
                if np.linalg.norm(measured - predicted) > MAX_POSITION_JUMP_M:
                    self.seed = previous_seed
                    return frame, Observation(
                        "TRACK_INCONSISTENT", previous_seed,
                        arc_sectors=observation.arc_sectors, rmse=observation.rmse,
                    )
                self.center_velocity = (
                    0.7 * self.center_velocity
                    + 0.3 * (measured - self.filtered_center) / dt
                )
                self.filtered_center = (
                    self.filtered_center + 0.6 * (measured - self.filtered_center)
                )
            observation.center = self.filtered_center.copy()
            observation.horizontal_range = math.hypot(
                observation.center[0], observation.center[1]
            )
        return frame, observation

    def _measure(self, gray, locked):
        margin = FRAME_MARGIN_PX * self.scale
        samples, _ = ellipse_samples(self.seed)
        if (samples.min(axis=0) < margin).any() or (
            samples.max(axis=0) >= np.asarray(self.camera.size) - margin
        ).any():
            return Observation("RIM_AT_IMAGE_EDGE", self.seed)
        if 2 * self.seed[3] < MINOR_MIN_PX * self.scale:
            return Observation("RIM_TOO_SMALL", self.seed)
        if not locked:
            return Observation("TRACK_LOST", self.seed)

        ksize = 5 if self.scale > 1.5 else 3
        smooth = cv2.GaussianBlur(gray.astype(np.float32), (ksize, ksize), 0.65 * self.scale)
        reference = self.seed.copy()
        reference[2], reference[3] = self.seed_axes
        measurement = _observe_edges(
            smooth, self.seed, scale=self.scale,
            reference=reference, prior_weight=self.prior_weight,
        )
        if measurement is None:
            return Observation("ARC_FIT_FAILED", self.seed)
        ellipse, count, sectors, rmse = measurement
        observation = Observation("ARC_SUPPORT_LOW", ellipse, arc_sectors=sectors, rmse=rmse)
        if sectors < MIN_ARC_SECTORS or count < MIN_EDGE_SAMPLES or rmse > MAX_EDGE_RMSE_PX * self.scale:
            return observation

        if self.scale > 1.5:
            inner = ellipse.copy()
            inner[2:4] *= 0.9
            points, contrast, inside = _edge_observations(smooth, inner, scale=self.scale)
            strong = (contrast >= 9.0) & (inside <= 115.0)
            inner_curve, _ = ellipse_samples(inner)
            distances = np.linalg.norm(
                inner_curve[:, None, :] - points[None, :, :], axis=2
            ).min(axis=0)
            inliers = strong & (distances < 2.4 * self.scale)
            inner_count = int(inliers.sum())
            inner_sectors = int(
                np.count_nonzero(inliers.reshape(12, 8).sum(axis=1) >= 2)
            )
            if inner_count < MIN_INNER_EDGE_SAMPLES or inner_sectors < MIN_INNER_ARC_SECTORS:
                observation.reason = "DUAL_EDGE_LOW"
                return observation

        result = min(
            circle_poses(ellipse, self.camera.k, self.radius),
            key=lambda pose: abs(self._height(pose) - self.height_difference),
            default=None,
        )
        if result is None or abs(self._height(result) - self.height_difference) > MAX_HEIGHT_RESIDUAL_M:
            observation.reason = "HEIGHT_INCONSISTENT"
            return observation

        center, _ = result
        distance_squared = float(center @ center) - self.height_difference**2
        if distance_squared <= 0:
            observation.reason = "HEIGHT_INCONSISTENT"
            return observation
        observation.center = OPTICAL_TO_BASE @ center
        if self.up_camera is not None:
            observation.center = observation.center.copy()
            observation.center[:2] *= self.range_scale
            observation.horizontal_range = float(
                np.linalg.norm(observation.center[:2])
            )
        else:
            observation.horizontal_range = math.sqrt(distance_squared)
        observation.reason = "ARC_AND_SCALE_OK"
        delta = ellipse - self.seed
        delta[4] = _angle_delta(delta[4])
        alpha = 0.55 if self.scale > 1.5 else 0.18
        self.seed = self.seed + alpha * delta
        return observation
