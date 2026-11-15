from pathlib import Path
from threading import Condition, Thread
import math
import os
import struct

HEADER = struct.Struct("<4sIQddddd")
MAGIC = b"SLDR"
VERSION = 1
POINT_SIZE = 24

def encoder_lidar_snapshot(frame) -> bytes:
    frame_id = int(frame.frame_id)
    timestamp = float(frame.timestamp_s)
    x, y, z = map(float, frame.sensor_world_xyz_m)
    yaw = float(frame.sensor_yaw_deg)
    raw = frame.raw_data

    if frame_id < 0 or not all(
        math.isfinite(v) for v in (timestamp, x, y, z, yaw)
    ):
        raise ValueError("Invalid LiDAR metadata")

    if len(raw) == 0 or len(raw) % POINT_SIZE != 0:
        raise ValueError("Invalid Semantic LiDAR point data")

    header = HEADER.pack(
        MAGIC, VERSION, frame_id, timestamp, x, y, z, yaw
    )
    return header + raw

def decode_lidar_snapshot(payload: bytes) -> dict:
    """Deserialize a complete LiDAR snapshot."""
    if len(payload) < HEADER.size:
        raise ValueError("Truncated LiDAR snapshot header")

    magic, version, frame_id, timestamp, x, y, z, yaw = (
        HEADER.unpack_from(payload)
    )
    if magic != MAGIC or version != VERSION:
        raise ValueError("Unknown LiDAR snapshot format")
    if not all(
        math.isfinite(v) for v in (timestamp, x, y, z, yaw)
    ):
        raise ValueError("Invalid LiDAR snapshot metadata")
    raw = payload[HEADER.size:]
    if not raw or len(raw) % POINT_SIZE != 0:
        raise ValueError("Invalid LiDAR snapshot point data")
    return {
        "frame_id": frame_id,
        "timestamp_s": timestamp,
        "sensor_world_xyz_m": (x, y, z),
        "sensor_yaw_deg": yaw,
        "raw_data": raw,
    }

def read_lidar_snapshot(path: Path) -> dict:
    return decode_lidar_snapshot(Path(path).read_bytes())

class LatestLidarPublisher:
    def __init__(self, path: Path):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)

        self._condition = Condition()
        self._pending = None
        self._closed = False
        self.errors = 0

        self._thread = Thread(
            target=self._write_loop,
            daemon=True,
            name="lidar-publisher",
        )
        self._thread.start()

    def publish(self, frame) -> bool:
        """Replace the pending scan; return immediately."""

        with self._condition:
            if self._closed:
                return False

            self._pending = frame
            self._condition.notify()
            return True
    def _write_loop(self) -> None:
        temporary = self.path.with_name(
            "."+self.path.name + ".tmp"
        )
        while True:
            with self._condition:
                while self._pending is None and not self._closed:
                    self._condition.wait()
                if self._pending is None:
                    return
                frame = self._pending
                self._pending = None
            try:
                temporary.write_bytes(
                    encoder_lidar_snapshot(frame)
                )
                os.replace(temporary, self.path)
            except (OSError, ValueError, struct.error) as exc:
                self.errors += 1
                print(
                    f"[LIDAR STREAM ERROR] {exc}",
                    flush=True,
                )
    def close(self) -> None:
        with self._condition:
            self._closed = True
            self._condition.notify_all()

        self._thread.join(timeout=5.0)

        if self._thread.is_alive():
            raise RuntimeError(
                "LiDAR publisher did not stop"
            )