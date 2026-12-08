import cv2
import numpy as np

from hoop_tracking.geometry import OPTICAL_TO_BASE


SIZE = (1280, 720)
BACKGROUND = (26, 22, 19)
PANEL = (36, 30, 25)
WHITE = (243, 243, 237)
MUTED = (174, 163, 151)
GREEN = (134, 217, 88)
ORANGE = (98, 157, 252)

REASONS = {
    "ARC_AND_SCALE_OK": ("Rim contour agrees with the", "calibrated circle model."),
    "RIM_AT_IMAGE_EDGE": ("Rim crosses the frame margin.", "The circle is only partly visible."),
    "RIM_TOO_SMALL": ("Rim short axis is below the", "resolution-scaled limit."),
    "TRACK_LOST": ("Too few stable image features.", "The tracking region is uncertain."),
    "ARC_FIT_FAILED": ("The circle fit could not be", "confirmed by this frame."),
    "ARC_SUPPORT_LOW": ("Too little consistent rim arc", "supports the measurement."),
    "HEIGHT_INCONSISTENT": ("The recovered circle disagrees", "with the measured height prior."),
    "TRACK_INCONSISTENT": ("Contour shape disagrees with the", "initialised rim geometry."),
    "DUAL_EDGE_LOW": ("The inner rim edge is not", "supported by this frame."),
}


def _text(image, value, x, y, scale=0.55, color=WHITE, weight=1):
    cv2.putText(image, value, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, weight, cv2.LINE_AA)


def render(frame, scene, sample, observation, camera):
    color = GREEN if observation.center is not None else ORANGE
    image = frame.copy()
    cx, cy, a, b, angle = observation.ellipse
    stroke = max(2, int(round(2 * image.shape[1] / 640)))
    cv2.ellipse(image, ((cx, cy), (2 * a, 2 * b), np.degrees(angle)), color, stroke, cv2.LINE_AA)
    if observation.center is not None:
        optical = OPTICAL_TO_BASE.T @ observation.center
        projected = camera.k @ optical
        point = tuple(np.rint(projected[:2] / projected[2]).astype(int))
        cv2.drawMarker(image, point, color, cv2.MARKER_CROSS, int(round(15 * image.shape[1] / 640)), stroke, cv2.LINE_AA)

    canvas = np.full((SIZE[1], SIZE[0], 3), BACKGROUND, np.uint8)
    _text(canvas, "Basketball rim tracking", 28, 43, 0.99, WHITE, 2)
    _text(canvas, "ROS 2 replay", 1100, 40, 0.69, MUTED)
    _text(canvas, scene["title"], 29, 71, 0.53, MUTED)
    h_img, w_img = image.shape[:2]
    scale_view = min(800 / w_img, 600 / h_img)
    rw, rh = int(round(w_img * scale_view)), int(round(h_img * scale_view))
    ox, oy = 28 + (800 - rw) // 2, 84 + (600 - rh) // 2
    canvas[oy:oy + rh, ox:ox + rw] = cv2.resize(image, (rw, rh))
    cv2.rectangle(canvas, (28, 84), (827, 683), (83, 73, 61), 1)
    _text(canvas, "Calibrated RGB  |  Background masked", 28, 705, 0.47, MUTED)

    cv2.rectangle(canvas, (850, 84), (1252, 683), PANEL, -1)
    cv2.rectangle(canvas, (850, 84), (855, 201), color, -1)
    _text(canvas, observation.status, 874, 126, 1.02, color, 2)
    for row, line in enumerate(REASONS[observation.reason]):
        _text(canvas, line, 875, 158 + 23 * row, 0.53)
    cv2.line(canvas, (871, 210), (1230, 210), (78, 67, 57), 1)

    _text(canvas, "base_link   /   position [m]", 875, 241, 0.53, MUTED)
    values = observation.center if observation.center is not None else (None, None, None)
    for index, (axis, value) in enumerate(zip(("X  forward", "Y  left", "Z  up"), values)):
        y = 284 + index * 44
        _text(canvas, axis, 875, y, 0.57, WHITE)
        _text(canvas, f"{value:+.3f}" if value is not None else "--", 1101, y, 0.74, color, 2)

    cv2.line(canvas, (871, 393), (1230, 393), (78, 67, 57), 1)
    _text(canvas, "Rim short axis" if observation.center is not None else "Search short axis", 875, 421, 0.49, MUTED)
    _text(canvas, f"{2 * b:.1f} px", 1101, 421, 0.54, WHITE)
    _text(canvas, "Supported arc sectors", 875, 452, 0.49, MUTED)
    _text(canvas, f"{observation.arc_sectors:02d} / 12" if np.isfinite(observation.rmse) else "--", 1101, 452)
    _text(canvas, "Fit residual", 875, 483, 0.49, MUTED)
    _text(canvas, f"{observation.rmse:.2f} px" if np.isfinite(observation.rmse) else "--", 1101, 483)
    _text(canvas, "Est. horizontal range", 875, 514, 0.49, MUTED)
    distance = observation.horizontal_range
    _text(canvas, f"{distance:.2f} m" if np.isfinite(distance) else "--", 1101, 514)

    cv2.line(canvas, (871, 541), (1230, 541), (78, 67, 57), 1)
    _text(canvas, f"Clip time   {sample.elapsed_ns / 1e9:05.2f} s", 875, 575, 0.58)
    sec, ns = divmod(sample.stamp_ns, 1_000_000_000)
    _text(canvas, f"stamp {sec}.{ns:09d}", 875, 606, 0.50, MUTED)
    _text(canvas, "/hoop/estimate", 875, 649, 0.54, MUTED)
    return canvas
