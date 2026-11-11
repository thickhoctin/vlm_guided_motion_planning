from __future__ import annotations

from dataclasses import dataclass
from math import hypot, isfinite, radians

@dataclass(frozen=True)
class VehicleGeometry:
    wheelbase_m: float
    max_steering_limit_rad:float
    front_ahead_m:float
    rear_axle_offset_m:float
    tracking_offset_m:float
    steering_curve: tuple[tuple[float, float], ...]

def read_vehicle_geometry(vehicle, *, use_rear_axle:bool = False) -> VehicleGeometry:
    physics_control = vehicle.get_physics_control()
    wheels = physics_control.wheels
    if len(wheels) != 4:
        raise RuntimeError("Expected 4 wheels")
    fl, fr, rl, rr = wheels
    front_x = (fl.position.x + fr.position.x) / 2.0
    front_y = (fl.position.y + fr.position.y) / 2.0
    rear_x = (rl.position.x + rr.position.x) / 2.0
    rear_y = (rl.position.y + rr.position.y) / 2.0

    transform = vehicle.get_transform()
    origin = transform.location
    forward = transform.get_forward_vector()
    max_steer = radians(fl.max_steer_angle)
    steering_curve = tuple(
        (float(point.x), float(point.y))
        for point in physics_control.steering_curve
    )

    values = (
        front_x, front_y, rear_x, rear_y,
        origin.x, origin.y, forward.x, forward.y,
        max_steer,
        *(value for pair in steering_curve for value in pair),
    )
    if not all(isfinite(value) for value in values):
        raise ValueError("Vehicle geometry contains a nonfinite value")
    if max_steer <= 0:
        raise ValueError("Maximum front steering angle must be positive")

    # Match the original driver exactly: wheel positions in world cm;
    # vehicle origin in world m. Project the offsets onto ego forward.
    wheelbase_m = hypot(front_x - rear_x, front_y - rear_y) / 100.0
    rear_axle_offset_m = (
        (origin.x - rear_x / 100.0) * forward.x
        + (origin.y - rear_y / 100.0) * forward.y
    )
    front_ahead_m = (
        (front_x / 100.0 - origin.x) * forward.x
        + (front_y / 100.0 - origin.y) * forward.y
    )

    if not 2.0 < wheelbase_m < 4.5:
        raise RuntimeError(
            f"Implausible wheelbase: {wheelbase_m:.3f}m. "
            "Check CARLA wheel-position units."
        )
    if not 0.5 < rear_axle_offset_m < 2.5:
        raise RuntimeError(
            "Unexpected rear-axle offset. "
            "Check wheel-coordinate frame and units."
        )

    return VehicleGeometry(
        wheelbase_m=wheelbase_m,
        max_steering_limit_rad=max_steer,
        front_ahead_m=front_ahead_m,
        rear_axle_offset_m=rear_axle_offset_m,
        tracking_offset_m=rear_axle_offset_m if use_rear_axle else 0.0,
        steering_curve=steering_curve,
    )