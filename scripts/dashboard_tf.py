"""Transform TransFuser predictions into the current LiDAR BEV."""

from math import cos, isfinite, radians, sin

from scripts.transfuser_observation import tf_predicted_world_xy

def tf_prediction_to_bev(prediction: dict, lidar_snapshot: dict, *, max_age_s: float = 3.0) -> tuple[list[float], list[float]]:
    """Return (right_m, forward_m) arrays for BEV plotting."""
    world_points = tf_predicted_world_xy(
        prediction,
        float(lidar_snapshot["timestamp_s"]),
        max_age_s=max_age_s
    )
    if not world_points:
        return [],[]

    # Origin and orientation of the current LiDaR scan
    sensor_x, sensor_y, _ = map(float, lidar_snapshot["sensor_world_xyz_m"],)
    yaw_deg = float(lidar_snapshot["sensor_yaw_deg"])
    if not all(isfinite(v) for v in (sensor_x, sensor_y, yaw_deg)):
        raise ValueError("Invalid LiDAR sensor pose")
    yaw = radians(yaw_deg)
    c, s = cos(yaw), sin(yaw)
    right_m = []
    forward_m = []
    for world_x, world_y in world_points:
        dx = world_x - sensor_x
        dy = world_y - sensor_y

        # Carla world -> sensor relative
        forward = c * dx + s * dy
        right = -s * dx + c * dy
        right_m.append(right)
        forward_m.append(forward)
    return right_m, forward_m