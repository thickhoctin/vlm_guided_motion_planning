from __future__ import annotations

from bisect import bisect_left
from math import cos, hypot, isfinite, radians, sin
from pathlib import Path
from queue import Empty, Full, Queue
from threading import Thread
import json


class RouteTargetProjector:

    def __init__(self, reference_route, distance_m = (40.0, 60.0, 80.0)):
        points = [(float(p[0]), float(p[1])) for p in reference_route]
        if len(points) < 2 or not all(isfinite(v) for p in points for v in p):
            raise ValueError("Need at least two finite route points")
        cleaned = [points[0]]
        for p in points[1:]:
            if hypot(p[0] - cleaned[-1][0], p[1] - cleaned[-1][1]) > 1e-6:
                cleaned.append(p)
        if len(cleaned) < 2:
            raise ValueError("Route has zero length")
        distances = tuple(float(d) for d in distance_m)
        if not distances or any(not isfinite(d) or d <= 0 for d in distances):
            raise ValueError("Target distances must be positive and finite")
        self.points = cleaned
        self.distances = distances
        self.arclength = [0.0]
        for a, b in zip(cleaned, cleaned[1:]):
            self.arclength.append(self.arclength[-1] + hypot(b[0] - a[0], b[1] - a[1]))
        self._progress_m = 0.0

    def _point_at(self, distance_m):
        if distance_m > self.arclength[-1] + 1e-9:
            return None 
        distance_m = min(distance_m, self.arclength[-1])
        i = min(max(1, bisect_left(self.arclength, distance_m)), len(self.points) - 1)
        a, b = self.points[i - 1], self.points[i]
        s0, s1 = self.arclength[i - 1], self.arclength[i]
        t = (distance_m - s0) / (s1 - s0)
        return (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))

    def project(self, x_m, y_m, yaw_deg):
        if not all(isfinite(v) for v in (x_m, y_m, yaw_deg)):
            raise ValueError("Ego pose must be finite")
        # Best projection onto the route, without jumping backwards when the route crosses itself
        best = None
        for i, (a, b) in enumerate(zip(self.points, self.points[1:])):
            dx, dy = b[0] - a[0], b[1] - a[1]
            length2 = dx * dx + dy * dy
            t = max(0.0, min(1.0, ((x_m - a[0]) * dx + (y_m - a[1]) * dy) / length2))
            closest_x, closest_y = a[0] + t * dx, a[1] + t * dy
            progress = self.arclength[i] + t * (self.arclength[i+1] - self.arclength[i])
            if progress + 0.5 < self._progress_m:
                continue
            dist2 = (x_m - closest_x) ** 2 + (y_m - closest_y) ** 2
            if best is None or dist2 < best[0]:
                best = (dist2, progress)
        if best is None:
            progress = self._progress_m
            lateral_error_m = None
        else:
            lateral_error_m = best[0] ** 0.5
            progress = max(self._progress_m, best[1])
        self._progress_m = progress
        heading = radians(yaw_deg)
        c, s = cos(heading), sin(heading)
        targets = {}
        for distance in self.distances:
            point = self._point_at(progress + distance)
            key = str(int(distance)) if distance.is_integer() else str(distance)
            if point is None:
                targets[key] = None
            else:
                dx, dy = point[0] - x_m, point[1] - y_m
                targets[key] = [c * dx + s * dy, s * dx - c * dy]
        return {
            "progress_m" : progress,
            "remaining_m" : max(0.0, self.arclength[-1] - progress),
            "cross_track_distance_m": lateral_error_m,
            "target_points_ego_forward_left_m": targets,
        }

class TransfuserShadowRecorder:
    """Record 2-Hz pairs to disk in a bounded background writer thread.
    """
    def __init__(
        self, run_dir, reference_route, *, start_frame_id,
        sim_dt_s=0.05, sample_every_frames=10, past_offset_frames=20,
        rear_axle_offset_m=0.0, max_queue=8,    
    ):
        if(sim_dt_s <= 0 or not isfinite(sim_dt_s) 
           or sample_every_frames < 1 or past_offset_frames < 1
           or max_queue < 1 or rear_axle_offset_m < 0
           or not isfinite(rear_axle_offset_m)):
            raise ValueError("Invalid shadow-recording configuration")
        self.start_frame_id = int(start_frame_id)
        self.dt = float(sim_dt_s)
        self.every = int(sample_every_frames)
        self.past_offset = int(past_offset_frames)
        self.rear_offset = float(rear_axle_offset_m)
        self.route = RouteTargetProjector(reference_route)
        self.run_dir = Path(run_dir)
        (self.run_dir / "frames").mkdir(parents=True, exist_ok=True)
        # Exclusive creation prevents overwriting an earlier benchmark run.
        self._manifest = (self.run_dir / "samples.jsonl").open("x", encoding="utf-8")
        self._queue = Queue(maxsize=max_queue)
        self._closed = False
        self.queued = 0
        self.saved = 0
        self.skipped = 0
        self.dropped = 0
        self.errors = []
        self._writer = Thread(target=self._write_loop, daemon=True)
        self._writer.start()

    def due(self, frame_id):
        elapsed = frame_id - self.start_frame_id
        return elapsed >= self.past_offset and elapsed % self.every == 0

    def capture(
        self, *, buffer, frame_id, timestamp_s,
        actor_x_m, actor_y_m, yaw_deg, speed_mps, timeout_s=0.3,
    ):
        """Queue an aligned observation, returning a diagnostic status string."""
        if self._closed:
            return "closed"
        if not self.due(frame_id):
            return "not_due"
        if not all(isfinite(v) for v in (
            timestamp_s, actor_x_m, actor_y_m, yaw_deg, speed_mps
        )) or speed_mps < 0:
            self.skipped += 1
            return "invalid_state"
        try:
            now = buffer.wait_for(frame_id, timeout_s=timeout_s)
            past, matched_now = buffer.history(frame_id, count=2, stride_frames=self.past_offset)
        except (LookupError, TimeoutError, RuntimeError):
            self.skipped += 1
            return "missing_frames"
        tolerance = max(0.01, self.dt * 1.5)
        if (matched_now.frame_id != now.frame_id
                or abs(now.timestamp_s - timestamp_s) > tolerance
                or abs((now.timestamp_s - past.timestamp_s) - self.past_offset * self.dt) > tolerance):
            self.skipped += 1
            return "timestamp_mismatch"

        heading = radians(yaw_deg)
        rear_x = actor_x_m - self.rear_offset * cos(heading)
        rear_y = actor_y_m - self.rear_offset * sin(heading)
        route_data = self.route.project(rear_x, rear_y, yaw_deg)
        # If route left < 80m
        targets = route_data["target_points_ego_forward_left_m"]

        if any(target is None for target in targets.values()):
            self.skipped += 1
            return "insufficient_route_horizon"
        now_name = f"frames/{frame_id:08d}_now.jpg"
        past_name = f"frames/{frame_id:08d}_past.jpg"
        record = {
            "frame_id": frame_id,
            "timestamp_s": timestamp_s,
            "past_frame_id": past.frame_id,
            "past_timestamp_s": past.timestamp_s,
            "camera_now": now_name,
            "camera_past": past_name,
            "ego_speed_mps": speed_mps,
            "ego_rear_axle_carla_world_xy_m": [rear_x, rear_y],
            "ego_yaw_carla_deg": yaw_deg,
            "route": route_data,
            "source": "CARLA actor ground truth, diagnostic only",
            "model_sensor_rig_matched": False,
        }
        try:
            self._queue.put_nowait((record, past, now))
        except Full:
            self.dropped += 1
            return "queue_full"
        self.queued += 1
        return "queued"

    def _write_loop(self):
        while True:
            job = self._queue.get()
            try:
                if job is None:
                    return
                record, past, now = job
                past.save_rgb(self.run_dir / record["camera_past"])
                now.save_rgb(self.run_dir / record["camera_now"])
                self._manifest.write(json.dumps(record, allow_nan=False) + "\n")
                self._manifest.flush()
                self.saved += 1
            except Exception as exc:
                self.errors.append(str(exc))
            finally:
                self._queue.task_done()

    def close(self):
        if self._closed:
            return
        self._closed = True
        # A tiny bounded queue keeps this finite, even during a slow disk write.
        self._queue.put(None)
        self._writer.join(timeout=30.0)
        if self._writer.is_alive():
            self.errors.append("Writer did not finish in 30 seconds")
        else:
            self._manifest.close()
        print(
            f"[TF SHADOW] saved={self.saved} queued={self.queued} "
            f"skipped={self.skipped} dropped={self.dropped} "
            f"errors={len(self.errors)} run_dir={self.run_dir}"
        )
        for error in self.errors[:3]:
            print(f"[TF SHADOW ERROR] {error}")

def tf_predicted_world_xy(
    prediction: dict,
    current_sim_time_s: float,
    *,
    max_age_s: float = 3.0,
    display_horizon_s: float = 2.5,
) -> list[tuple[float, float]]:
    age = current_sim_time_s - float(prediction["capture_sim_time_s"])
    if not isfinite(age) or age < 0 or age > max_age_s:
        return []
    x0, y0 = map(
        float,
        prediction["ego_rear_axle_carla_world_xy_m"],
    )
    yaw_deg = float(prediction["ego_yaw_carla_deg"])
    if not all(isfinite(v) for v in (x0, y0, yaw_deg)):
        return []
    yaw = radians(yaw_deg)
    c, s = cos(yaw), sin(yaw)
    times = prediction["time_s"]
    poses = prediction["poses_ego_forward_left_yaw_rad"]

    if len(times) != len(poses):
        return []
    world_points = []
    for t, pose in zip(times, poses):
        t= float(t)
        if not isfinite(t) or len(pose) != 3:
            return []
        forward, left, _ = map(float, pose)
        if not all(isfinite(v) for v in pose):
            return []
        # Ignore prediction in the past
        if t <= age or t > age +display_horizon_s:
            continue
        # Transfuser -> Carla
        world_x = x0 + c * forward + s * left
        world_y = y0 + s * forward - c * left
        world_points.append((world_x, world_y))
    return world_points