"""Draw the lane corridor, lead vehicle and warning on a frame."""

import cv2
import numpy as np

from .geometry import Camera, path_offset

GREEN, AMBER, RED = (110, 200, 60), (0, 180, 255), (50, 50, 235)
WHITE, DARK = (255, 255, 255), (32, 28, 26)
FONT = cv2.FONT_HERSHEY_DUPLEX


def _corridor(camera: Camera, curvature, far_m, half_width=1.2):
    z = np.linspace(6.0, max(far_m, 12.0), 24)
    v = camera.horizon_v + camera.focal_px * camera.height_m / z
    center = np.array([path_offset(d, curvature) for d in z])
    left = camera.center_u + camera.focal_px * (center - half_width) / z
    right = camera.center_u + camera.focal_px * (center + half_width) / z
    return np.concatenate(
        [np.column_stack([left, v]), np.column_stack([right, v])[::-1]]
    ).astype(np.int32)


def _text(image, text, origin, scale, color, thickness=1):
    cv2.putText(image, text, origin, FONT, scale, color, thickness, cv2.LINE_AA)


def draw(frame, camera, output, ego_speed_mps=None, curvature=0.0, note=None):
    image = frame.copy()
    lead, warn = output.lead, output.warn
    color = RED if warn else AMBER if lead is not None and lead.ttc_s < 6 else GREEN
    unit = camera.width / 1164

    far = lead.camera_distance_m if lead is not None else 45.0
    layer = image.copy()
    cv2.fillPoly(layer, [_corridor(camera, curvature, min(far, 60.0))], color)
    image = cv2.addWeighted(layer, 0.28, image, 0.72, 0)

    if lead is not None:
        x0, y0, x1, y1 = (int(v) for v in lead.box)
        cv2.rectangle(image, (x0, y0), (x1, y1), color, max(int(3 * unit), 1), cv2.LINE_AA)
        label = f"{lead.distance_m:.0f} m"
        (w, h), _ = cv2.getTextSize(label, FONT, 0.8 * unit, 1)
        pad = int(6 * unit)
        cv2.rectangle(image, (x0, y0 - h - 2 * pad), (x0 + w + 2 * pad, y0), color, -1)
        _text(image, label, (x0 + pad, y0 - pad), 0.8 * unit, WHITE)

    bar = int(64 * unit)
    image[:bar] = (image[:bar] * 0.25 + np.array(DARK) * 0.75).astype(np.uint8)
    fields = []
    if ego_speed_mps is not None:
        fields.append(f"Speed {ego_speed_mps * 3.6:.0f} km/h")
    if lead is None:
        fields.append("No vehicle in lane")
    else:
        fields.append(f"Camera {lead.distance_m:.0f} m")
        fields.append(
            f"Impact in {lead.ttc_s:.1f} s" if lead.ttc_s < 10 else "Not closing in"
        )
    if note:
        fields.append(note)
    x = int(18 * unit)
    for field in fields:
        _text(image, field, (x, int(42 * unit)), 0.85 * unit, WHITE)
        x += cv2.getTextSize(field, FONT, 0.85 * unit, 1)[0][0] + int(34 * unit)

    if warn:
        height, width = image.shape[:2]
        cv2.rectangle(image, (0, 0), (width - 1, height - 1), RED, int(14 * unit))
        text = "BRAKE - VEHICLE AHEAD"
        scale = 1.6 * unit
        (w, h), _ = cv2.getTextSize(text, FONT, scale, 2)
        x, y = (width - w) // 2, bar + int(70 * unit)
        pad = int(16 * unit)
        cv2.rectangle(image, (x - pad, y - h - pad), (x + w + pad, y + pad), RED, -1)
        _text(image, text, (x, y), scale, WHITE, 2)
    return image
