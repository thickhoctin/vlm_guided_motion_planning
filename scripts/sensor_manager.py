"""CARLA RGB camera capture without simulation-clock or vehicle-control ownership."""

from collections import deque
from dataclasses import dataclass
from pathlib import Path 
from threading import (Condition, Lock)
import time

@dataclass(frozen=True)
class RGBFrame:
    frame_id: int
    timestamp_s:float
    width: int
    height: int
    bgra: bytes
    def save_rgb(self, path: Path) -> None:
        """Convert CARLA BGRA pixels into an RGB image on disk."""
        from PIL import Image
        path = Path(path)
        path.parent.mkdir(parents=True,exist_ok=True)
        rgb = Image.frombytes(
            "RGBA", (self.width, self.height), self.bgra, "raw", "BGRA"
        ).convert("RGB")
        rgb.save(path)

class CameraBuffer:
    def __init__(self, max_frames: int = 64):
        if max_frames < 1:
            raise ValueError("max_frames must be positive")
        self._frames = deque(maxlen=max_frames)
        self._condition = Condition()
        self._closed = False
    def on_image(self, image) -> None:
        frame = RGBFrame(
            frame_id=int(image.frame),
            timestamp_s=float(image.timestamp),
            width=int(image.width),
            height=int(image.height),
            bgra=bytes(image.raw_data),
        )
        with self._condition:
            if self._closed:
                return
            self._frames.append(frame)
            self._condition.notify_all()
    def wait_for(self, frame_id:int, timeout_s:float = 5.0) -> RGBFrame:
        """Wait for the exact CARLA simulation frame, never the nearest one."""
        if timeout_s < 0:
            raise ValueError("timeout must be non negative")
        deadline = time.monotonic() + timeout_s
        with self._condition:
            while True:
                for frame in self._frames:
                    if frame.frame_id == frame_id:
                        return frame
                if self._closed:
                    raise RuntimeError("Camera buffer is closed")
                if self._frames and frame_id < self._frames[0].frame_id:
                    raise LookupError(f"Frame {frame_id} is no longer buffered")
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError(f"Timeout waiting for camera frame {frame_id}")
                self._condition.wait(remaining)
    def latest(self) -> RGBFrame | None:
        with self._condition:
            return self._frames[-1] if self._frames else None
    def history(self, ending_frame_id:int, count: int, stride_frames:int = 1) -> list[RGBFrame]:
        if count < 1 or stride_frames < 1:
            raise ValueError("count and stride_frames must be positive")
        required = [
            ending_frame_id - i * stride_frames for i in reversed(range(count))
        ]
        with self._condition:
            buffered = {frame.frame_id: frame for frame in self._frames}
            if any(frame_id not in buffered for frame_id in required):
                raise LookupError(f"Missing frame(s) for sequence {required}")
            return [buffered[frame_id] for frame_id in required]
        
    def close(self) -> None:
        with self._condition:
            self._closed = True
            self._condition.notify_all()

class FrontCamera:
    def __init__(self, world, vehicle, *, max_frames:int = 64):
        import carla

        self.buffer = CameraBuffer(max_frames=max_frames)
        self.sensor = None
        blueprint = world.get_blueprint_library().find("sensor.camera.rgb")
        blueprint.set_attribute("image_size_x","640")
        blueprint.set_attribute("image_size_y","360")
        blueprint.set_attribute("fov", "90")
        blueprint.set_attribute("sensor_tick", "0.0")
        mount = carla.Transform(
            carla.Location(x=1.5, y=0.0, z=2.4),
            carla.Rotation(pitch=-10.0)
        )
        sensor = world.spawn_actor(blueprint, mount, attach_to=vehicle)
        self.sensor = sensor
        try:
            sensor.listen(self.buffer.on_image)
        except Exception:
            self.close()
            raise
    def close(self) -> None:
        """Stop and destroy the camera safely."""
        self.buffer.close()

        if self.sensor is not None:
            sensor = self.sensor
            self.sensor = None

            try:
                sensor.stop()
            finally:
                sensor.destroy()

@dataclass(frozen=True)
class SematicLidarFrame:
    frame_id:int
    timestamp_s:float
    raw_data: bytes
    sensor_world_xyz_m:tuple[float, float, float]
    sensor_yaw_deg: float

class SemanticLidarBuffer:
    def __init__(self, max_frames: int = 4):
        if max_frames < 1:
            raise ValueError("max_frames must be positive")
        self._frames = deque(maxlen=max_frames)
        self._lock = Lock()
        self._closed = False
    def on_measurement(self, measurement) -> None:
        transform = measurement.transform
        location = transform.location
        frame = SematicLidarFrame(
            frame_id=int(measurement.frame),
            timestamp_s=float(measurement.timestamp),
            raw_data=bytes(measurement.raw_data),
            sensor_world_xyz_m=(
                float(location.x),
                float(location.y),
                float(location.z),
            ),
            sensor_yaw_deg=float(transform.rotation.yaw),
        )
        with self._lock:
            if not self._closed:
                self._frames.append(frame)
    def latest(self) -> SematicLidarFrame | None:
        with self._lock:
            return self._frames[-1] if self._frames else None
    def close(self) -> None:
        with self._lock:
            self._closed = True

class SemanticLidar:
    """CARLA Semantic LiDAR sensor attached to the ego vehicle."""
    def __init__(self, world, vehicle, *, max_frames = 4):
        import carla
        self.buffer = SemanticLidarBuffer(max_frames)
        self.sensor = None

        blueprint = world.get_blueprint_library().find(
            "sensor.lidar.ray_cast_semantic"
        )
        blueprint.set_attribute("range", "80")
        blueprint.set_attribute("channels", "32")
        blueprint.set_attribute("points_per_second", "120000")
        blueprint.set_attribute("rotation_frequency", "20")
        blueprint.set_attribute("sensor_tick", "0.0")
        mount = carla.Transform(
            carla.Location(x=0.0, y=0.0, z=2.5),
            carla.Rotation(pitch=0.0, yaw=0.0, roll=0.0),
        )
        sensor = world.spawn_actor(
            blueprint,
            mount,
            attach_to=vehicle,
        )
        self.sensor = sensor
        try:
            sensor.listen(self.buffer.on_measurement)
        except Exception:
            self.close()
            raise
    def close(self) -> None:
        self.buffer.close()
        if self.sensor is not None:
            sensor = self.sensor
            self.sensor = None
            try:
                sensor.stop()
            finally:
                sensor.destroy()