"""Camera geometry and the ego-lane corridor."""

from dataclasses import dataclass


@dataclass(frozen=True)
class Camera:
    """Pinhole dashcam.

    ``center_u`` and ``horizon_v`` are where the straight-ahead direction of
    travel meets the horizon in the image. They absorb the mounting yaw and
    pitch, so no other extrinsic calibration is needed.
    """

    width: int
    height: int
    focal_px: float
    center_u: float
    horizon_v: float
    height_m: float = 1.35
    bumper_offset_m: float = 1.7  # lens to front bumper

    def road_crop(self):
        """2:1 crop around the horizon, 75% of the frame width."""
        w = min(int(self.width * 0.751), 2 * self.height)
        h = w // 2
        x0 = int(min(max(self.center_u - w / 2, 0), self.width - w))
        y0 = int(min(max(self.horizon_v - h * 190 / 437, 0), self.height - h))
        return x0, y0, x0 + w, y0 + h

    def ground_distance(self, bottom_v: float) -> float | None:
        """Lens-to-object distance assuming a flat road."""
        drop = bottom_v - self.horizon_v
        return self.focal_px * self.height_m / drop if drop > 2.0 else None

    def lateral_offset(self, u: float, distance_m: float) -> float:
        """Metres right of the direction of travel."""
        return (u - self.center_u) * distance_m / self.focal_px


def path_offset(distance_m: float, curvature: float) -> float:
    """Metres right of straight ahead that the ego path reaches."""
    return 0.5 * curvature * distance_m * distance_m
