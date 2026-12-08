"""Metric initialization from the known rim geometry.

The phone ships with a nominal pinhole model.  The static rim seeds and the
measured horizontal distances/heights are used to recover a shared effective
focal pair once, then a per-scene gravity direction for the height prior.
"""

import cv2
import numpy as np

from hoop_tracking.geometry import Camera, fit_ellipse


def _rotation_from_vector(vector):
    angle = float(np.linalg.norm(vector))
    if angle < 1e-12:
        return np.eye(3)
    axis = np.asarray(vector, dtype=float) / angle
    cross = np.array(
        [[0.0, -axis[2], axis[1]], [axis[2], 0.0, -axis[0]], [-axis[1], axis[0], 0.0]]
    )
    return np.eye(3) + np.sin(angle) * cross + (1.0 - np.cos(angle)) * (cross @ cross)


def _look_at(center):
    forward = np.asarray(center, dtype=float)
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, np.array([0.0, 0.0, 1.0]))
    right /= np.linalg.norm(right)
    down = np.cross(forward, right)
    return np.vstack([right, down, forward])



def _vector_from_rotation(matrix):
    angle = float(np.arccos(np.clip((np.trace(matrix) - 1.0) / 2.0, -1.0, 1.0)))
    if angle < 1e-9:
        return np.zeros(3)
    axis = np.array(
        [
            matrix[2, 1] - matrix[1, 2],
            matrix[0, 2] - matrix[2, 0],
            matrix[1, 0] - matrix[0, 1],
        ]
    ) / (2.0 * np.sin(angle))
    return axis * angle


def _centered_initial(camera, seed, base):
    ray = np.linalg.solve(camera.k, np.array([seed[0], seed[1], 1.0]))
    ray /= np.linalg.norm(ray)
    cross = np.cross(np.array([0.0, 0.0, 1.0]), ray)
    sine = float(np.linalg.norm(cross))
    cosine = float(ray[2])
    if sine < 1e-12:
        align = np.eye(3)
    else:
        axis = cross / sine
        skew = np.array(
            [[0.0, -axis[2], axis[1]], [axis[2], 0.0, -axis[0]], [-axis[1], axis[0], 0.0]]
        )
        align = np.eye(3) + sine * skew + (1.0 - cosine) * (skew @ skew)
    return [_vector_from_rotation(align)]


def _roll_rotation(angle):
    return np.array(
        [
            [np.cos(angle), -np.sin(angle), 0.0],
            [np.sin(angle), np.cos(angle), 0.0],
            [0.0, 0.0, 1.0],
        ]
    )


def _project_circle(center, rotation, camera, fx, fy, radius):
    angles = np.linspace(0.0, 2.0 * np.pi, 180, endpoint=False)
    points = np.column_stack(
        (
            center[0] + radius * np.cos(angles),
            center[1] + radius * np.sin(angles),
            np.full_like(angles, center[2]),
        )
    )
    optical = points @ rotation.T
    cx, cy = camera.k[0, 2], camera.k[1, 2]
    pixels = np.column_stack(
        (
            fx * optical[:, 0] / optical[:, 2] + cx,
            fy * optical[:, 1] / optical[:, 2] + cy,
        )
    )
    return fit_ellipse(pixels)


def _ellipse_residual(ellipse, seed):
    return np.array(
        [
            (ellipse[0] - seed[0]) / 2.0,
            (ellipse[1] - seed[1]) / 2.0,
            (ellipse[2] - seed[2]) / 2.0,
            (ellipse[3] - seed[3]) / 2.0,
            (ellipse[4] - seed[4]) * 300.0,
        ]
    )


def _least_squares(residual, initial, lower, upper, iterations=40):
    parameters = np.asarray(initial, dtype=float)
    best_cost = float(np.sum(residual(parameters) ** 2))
    best_parameters = parameters.copy()
    damping = 1e-2
    for _ in range(iterations):
        current = residual(parameters)
        jacobian = np.empty((len(current), len(parameters)))
        for column in range(len(parameters)):
            step = np.zeros(len(parameters))
            step[column] = 1e-4
            jacobian[:, column] = (residual(parameters + step) - current) / step[column]
        normal = jacobian.T @ jacobian + damping * np.eye(len(parameters))
        try:
            update = np.linalg.solve(normal, -jacobian.T @ current)
        except np.linalg.LinAlgError:
            break
        trial = np.clip(parameters + update, lower, upper)
        trial_cost = float(np.sum(residual(trial) ** 2))
        if trial_cost < best_cost:
            best_cost = trial_cost
            best_parameters = trial.copy()
        if trial_cost < float(np.sum(current**2)):
            parameters = trial
            damping = max(damping * 0.5, 1e-6)
        else:
            damping = min(damping * 2.0, 1e3)
        if np.linalg.norm(update) < 1e-9:
            break
    return best_cost, best_parameters


def calibrate_pose_from_seed(camera, seed, radius, horizontal_distance, height_difference):
    """Recover the gravity direction for one static rim seed.

    The focal pair is assumed calibrated.  Returns ``(rotation, up_camera,
    residual)``; ``up_camera`` is ``None`` when the fit is not usable.
    """
    center = np.array([horizontal_distance, 0.0, height_difference], dtype=float)
    base = _look_at(center)

    def residual(parameters):
        rotation = _rotation_from_vector(parameters) @ base
        ellipse = _project_circle(
            center, rotation, camera, camera.k[0, 0], camera.k[1, 1], radius
        )
        return _ellipse_residual(ellipse, seed)

    centered = _centered_initial(camera, seed, base)
    initials = [centered[0], np.zeros(3), np.array([0.0, -0.1, 0.0])]
    for roll in (-0.2, -0.1, 0.0, 0.1, 0.2):
        alignment = _rotation_from_vector(centered[0]) @ _roll_rotation(roll)
        initials.append(_vector_from_rotation(alignment))
    best = None
    for initial in initials:
        candidate = _least_squares(
            residual, initial, np.full(3, -0.7), np.full(3, 0.7)
        )
        if best is None or candidate[0] < best[0]:
            best = candidate
    if best is None or not np.isfinite(best[0]) or np.sqrt(best[0] / 5.0) > 4.0:
        return None, None, float("inf")
    rotation = _rotation_from_vector(best[1]) @ base
    return rotation, rotation @ np.array([0.0, 0.0, 1.0]), float(np.sqrt(best[0] / 5.0))
