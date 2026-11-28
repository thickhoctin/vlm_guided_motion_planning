from dataclasses import dataclass
import math
import time
import json
from pathlib import Path

@dataclass(frozen=True)
class TrajectoryPoint:
    x_m: float
    y_m: float
    yaw_deg: float
    time_from_now_s: float

def decode_tf_trajectory(prediction: dict, current_sim_time_s: float, *, max_age_s: float = 1.0) -> list[TrajectoryPoint]:
    capture_time = float(prediction["capture_sim_time_s"])
    age = current_sim_time_s - capture_time

    if not math.isfinite(age):
        raise ValueError("Invalid prediction age")
    if not 0.0 <= age <= max_age_s:
        raise ValueError("Stale for future prediction")
    x0, y0 = map(float, prediction["ego_rear_axle_carla_world_xy_m"])
    yaw_deg = float(prediction["ego_yaw_carla_deg"])
    if not math.isfinite(yaw_deg):
        raise ValueError("Invalid yaw deg")
    times = prediction["time_s"]
    poses = prediction["poses_ego_forward_left_yaw_rad"]
    if not math.isfinite(x0) or not math.isfinite(y0):
        raise ValueError("Invalid trajectory structure")
    yaw = math.radians(yaw_deg)
    c, s = math.cos(yaw), math.sin(yaw)
    trajectory = []
    if len(times) != len(poses) or len(times) == 0:
        raise ValueError("Invalid trajectory structure")
    previous_time = -math.inf
    for time, pose in zip(times, poses):
        time = float(time)
        if time <= previous_time or time <= 0.0:
            raise ValueError("Invalid timestamp")
        previous_time = time
        if not math.isfinite(time) or len(pose) != 3:
            raise ValueError("Invalid time or pose")
        forward, left, local_yaw = map(float, pose)
        if not all(math.isfinite(v) for v in (forward, left, local_yaw)):
            raise ValueError("Non-finite trajactory pose")
        # Ignore prediction in the past
        if time <= age:
            continue
        # Convert to world coordinates
        world_x = x0 + c * forward + s * left
        world_y = y0 + s * forward - c * left
        world_yaw = yaw_deg - math.degrees(local_yaw)
        trajectory.append(TrajectoryPoint(world_x,world_y, world_yaw, time - age))
    if not trajectory:
        raise ValueError("No remaining future points")
    return trajectory

def validate_tracking_trajectory(
    trajectory: list[TrajectoryPoint],
    *,
    min_points: int = 2,
) -> None:
    if len(trajectory) < min_points:
        raise ValueError("Invalid trajectory")
    previous_time = -math.inf
    for point in trajectory:
        if not math.isfinite(point.x_m) or not math.isfinite(point.y_m) or not math.isfinite(point.yaw_deg) or not math.isfinite(point.time_from_now_s):
            raise ValueError("Non-finite point")
        if point.time_from_now_s <= 0.0:
            raise ValueError("Invalid time")
        dt = point.time_from_now_s - previous_time
        if dt <= 0.0: 
            raise ValueError("Invalid timestamp")
        previous_time = point.time_from_now_s

def estimate_tf_speed(trajectory: list[TrajectoryPoint], *, speed_window_s:float = 3.0, max_speed_mps:float = 3.0) -> float:
    validate_tracking_trajectory(trajectory=trajectory)
    
    if not math.isfinite(speed_window_s) or not math.isfinite(max_speed_mps) or speed_window_s <= 0.0 or max_speed_mps <= 0.0:
        raise ValueError("Invalid parameters")
    
    distance_m = 0.0
    duration_s = 0.0
    
    for previous, current in zip(trajectory, trajectory[1:]):
        distance_m += math.hypot(
            current.x_m - previous.x_m,
            current.y_m - previous.y_m,
        )
        duration_s += current.time_from_now_s - previous.time_from_now_s
        if duration_s >= speed_window_s or math.isclose(
            duration_s,
            speed_window_s,
            rel_tol=0.0,
            abs_tol=1e-9,
        ):
            break
    if not math.isfinite(duration_s) or duration_s <= 0.0:
        raise ValueError("Invalid trajectory duration")
    speed_mps = distance_m / duration_s
    return min(speed_mps, max_speed_mps)

def select_tf_target(trajectory: list[TrajectoryPoint], ego_x_m:float, ego_y_m:float, ego_yaw_deg:float, *, lookahead_m:float = 3.0,) -> TrajectoryPoint:
    validate_tracking_trajectory(trajectory)
    if not math.isfinite(ego_x_m) or not math.isfinite(ego_y_m) or not math.isfinite(ego_yaw_deg) or not math.isfinite(lookahead_m):
        raise ValueError("Invalid tf parameters")
    if lookahead_m <= 0.0:
        raise ValueError("Invalid lookahead")
    ego_yaw = math.radians(ego_yaw_deg)
    c, s = math.cos(ego_yaw), math.sin(ego_yaw)
    last_forward = None
    for point in trajectory:
        dx = point.x_m - ego_x_m
        dy = point.y_m - ego_y_m
        forward = dx * c + dy * s
        if forward <= 0.25:
            continue
        last_forward = point
        distance_m = math.hypot(dx, dy)
        if distance_m >= lookahead_m:
            return point
    if last_forward is not None:
        return last_forward
    raise ValueError("No foward point exits")

def read_tf_trajectory(prediction_path: Path, current_sim_time_s: float, current_frame_id:int, *, max_age_s: float = 1.0,) -> tuple[int, float, list[TrajectoryPoint]]:
    try:
        prediction = json.loads(
            prediction_path.read_text(encoding="utf-8")
        )
        if type(prediction) is not dict:
            raise ValueError("Prediction must be a dict")
        frame_id = prediction["frame_id"]
        if type(frame_id) is not int or frame_id < 0:
            raise ValueError("Invalid frame id")
        if frame_id > current_frame_id:
            raise ValueError("Prediction frame is in the future")
        trajectory = decode_tf_trajectory(prediction, current_sim_time_s, max_age_s=max_age_s)
        validate_tracking_trajectory(trajectory)
        capture_time = float(prediction["capture_sim_time_s"])
        age_s = current_sim_time_s - capture_time
        return frame_id, age_s, trajectory

    except FileNotFoundError as exc:
        raise ValueError("Waiting for first prediction") from exc
    except (
        OSError,
        ValueError,
        KeyError,
        TypeError,
        OverflowError,
    ) as exc:
        raise ValueError(f"Invalid prediction: {exc}") from exc

    
