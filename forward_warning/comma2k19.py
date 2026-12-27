"""comma2k19 access and the radar answer key.

comma2k19 (https://github.com/commaai/comma2k19, MIT licence) has real dashcam
video together with the car's own radar, speed and pose logs. Single segments
are read straight out of the 9 GB archives with HTTP range requests.
"""

import io
import urllib.request
import zipfile
from dataclasses import dataclass
from pathlib import Path

import numpy as np

URL = (
    "https://huggingface.co/datasets/commaai/comma2k19/"
    "resolve/main/raw_data/Chunk_{}.zip"
)
LOGS = {
    "frame_t": "global_pose/frame_times",
    "position": "global_pose/frame_positions",
    "orientation": "global_pose/frame_orientations",
    "velocity": "global_pose/frame_velocities",
    "radar_t": "processed_log/CAN/radar/t",
    "radar": "processed_log/CAN/radar/value",
    "speed_t": "processed_log/CAN/speed/t",
    "speed": "processed_log/CAN/speed/value",
    "gyro_t": "processed_log/IMU/gyro/t",
    "gyro": "processed_log/IMU/gyro/value",
}
WIDTH, HEIGHT, FOCAL_PX = 1164, 874, 910.0


class _RemoteFile(io.RawIOBase):
    def __init__(self, url):
        self.url, self.pos = url, 0
        with self._open(0, 0) as reply:
            self.size = int(reply.headers["Content-Range"].split("/")[1])

    def _open(self, first, last):
        request = urllib.request.Request(
            self.url, headers={"Range": f"bytes={first}-{last}"}
        )
        return urllib.request.urlopen(request, timeout=120)

    def readable(self):
        return True

    def seekable(self):
        return True

    def tell(self):
        return self.pos

    def seek(self, offset, whence=0):
        self.pos = offset + (0, self.pos, self.size)[whence]
        return self.pos

    def readinto(self, buffer):
        count = min(len(buffer), self.size - self.pos)
        if count <= 0:
            return 0
        for attempt in range(4):
            try:
                with self._open(self.pos, self.pos + count - 1) as reply:
                    data = reply.read()
                if len(data) == count:
                    break
            except OSError:
                if attempt == 3:
                    raise
        else:
            raise OSError("Short read from " + self.url)
        buffer[:count] = data
        self.pos += count
        return count


@dataclass(frozen=True)
class SegmentId:
    """For example ``2/b0c9d2329ad1606b|2018-09-21--09-50-40/35``."""

    chunk: int
    route: str
    number: int

    @classmethod
    def parse(cls, text):
        chunk, route, number = text.strip().split("/")
        return cls(int(chunk), route, int(number))

    def folder(self, root):
        return Path(root) / self.route.replace("|", "_") / str(self.number)


class Archive:
    """One remote chunk of the dataset."""

    def __init__(self, chunk):
        self.chunk = chunk
        self.zip = zipfile.ZipFile(
            io.BufferedReader(_RemoteFile(URL.format(chunk)), 1 << 20)
        )
        self.names = set(self.zip.namelist())

    def _fetch(self, segment, name, target):
        if not target.exists():
            target.parent.mkdir(parents=True, exist_ok=True)
            partial = target.with_name(target.name + ".part")
            partial.write_bytes(
                self.zip.read(
                    f"Chunk_{self.chunk}/{segment.route}/{segment.number}/{name}"
                )
            )
            partial.replace(target)

    def fetch(self, segment, root, video=True):
        """Download a segment, plus the route logs its calibration needs."""
        prefix = f"Chunk_{self.chunk}/{segment.route}/"
        numbers = {
            int(n[len(prefix):].split("/")[0])
            for n in self.names
            if n.startswith(prefix) and n[len(prefix):].split("/")[0].isdigit()
        }
        for number in sorted(numbers):
            other = SegmentId(self.chunk, segment.route, number)
            for key, name in LOGS.items():
                if prefix + f"{number}/{name}" in self.names:
                    self._fetch(other, name, other.folder(root) / f"{key}.npy")
        if video:
            self._fetch(segment, "video.hevc", segment.folder(root) / "video.hevc")


def load_logs(folder):
    logs = {key: np.load(Path(folder) / f"{key}.npy") for key in LOGS}
    logs["speed"] = logs["speed"].ravel()
    logs["radar"] = logs["radar"].astype(float)
    return logs


def rotations(q):
    """Quaternions (w, x, y, z) to matrices that map camera axes to ECEF."""
    w, x, y, z = q.T
    return np.stack(
        [
            np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], -1),
            np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], -1),
            np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1),
        ],
        -2,
    )


def mount_angles(route_folder):
    """(yaw, pitch) slopes of the camera, one constant pair per route.

    This is the direction of travel seen by the camera, the same quantity an
    installer would set once per car.
    """
    slopes = []
    for folder in sorted(Path(route_folder).iterdir()):
        if (folder / "velocity.npy").exists():
            q = np.load(folder / "orientation.npy")
            v = np.load(folder / "velocity.npy")
            local = np.einsum("nji,nj->ni", rotations(q), v)
            local = local[local[:, 0] > 5]
            slopes.append(local[:, 1:] / local[:, :1])
    return np.median(np.concatenate(slopes), axis=0)


def yaw_rate(folder, frame_t):
    """Gyro yaw rate (positive right) with the bias of earlier segments removed."""
    folder = Path(folder)
    earlier = []
    for number in range(max(0, int(folder.name) - 4), int(folder.name)):
        path = folder.parent / str(number) / "gyro.npy"
        if path.exists():
            earlier.append(np.median(np.load(path)[:, 2]))
    rate = np.interp(frame_t, np.load(folder / "gyro_t.npy"), np.load(folder / "gyro.npy")[:, 2])
    return rate - (np.median(earlier) if earlier else np.median(rate))


CLEAR, LEAD, UNSURE = 0, 1, -1


@dataclass(frozen=True)
class RadarLabel:
    """Answer key for one frame. Distances are from the front bumper."""

    kind: int
    distance_m: float = np.nan
    closing_mps: float = np.nan

    @property
    def ttc_s(self):
        if self.kind == LEAD and self.closing_mps > 1:
            return self.distance_m / self.closing_mps
        return np.inf


class RadarReference:
    """Which radar target, if any, is in the path the car then really drove.

    Frames the radar cannot settle are UNSURE and are left out of the scores:
    targets 1.2 to 2.4 m beside the path, objects that were never seen moving
    (signs and bridges look like stopped cars), oncoming traffic, and frames
    where the car moves below 3 m/s or the driven path is too short.
    """

    MAX_DISTANCE = 80.0
    HALF_WIDTH = 1.2
    MARGIN = 2.4

    def __init__(self, folder):
        logs = load_logs(folder)
        self.frame_t = logs["frame_t"]
        self.speed = np.interp(self.frame_t, logs["speed_t"], logs["speed"])
        self.logs = logs
        rot = rotations(logs["orientation"])
        local = np.einsum("nji,nj->ni", rot, logs["velocity"])
        moving = local[:, 0] > 5
        yaw = (
            np.median(local[moving, 1] / local[moving, 0]) if moving.sum() > 50 else 0.0
        )
        self.grid = np.arange(0, 121, 5.0)
        self.path = np.array(
            [self._driven_path(i, rot[i], yaw) for i in range(len(self.frame_t))]
        )
        self.targets = [[] for _ in self.frame_t]
        for t, x, left, rel in self._tracks():
            first, last = np.searchsorted(self.frame_t, [t[0], t[-1]])
            idx = np.arange(first, min(last, len(self.frame_t)))
            when = self.frame_t[idx]
            rel = np.interp(when, t, rel)
            has_moved = np.maximum.accumulate(np.abs(rel + self.speed[idx]) > 3)
            rows = zip(idx, np.interp(when, t, x), -np.interp(when, t, left), rel, has_moved)
            for i, *target in rows:
                self.targets[i].append(tuple(target))

    def _driven_path(self, i, rot, yaw):
        future = (self.logs["position"][i : i + 400 : 4] - self.logs["position"][i]) @ rot
        x = np.maximum.accumulate(future[:, 0])
        y = future[:, 1] - yaw * future[:, 0]
        keep = np.r_[True, np.diff(x) > 0.05]
        if keep.sum() < 2:
            return np.where(self.grid == 0, 0.0, np.nan)
        return np.interp(self.grid, x[keep], y[keep], right=np.nan)

    def _tracks(self):
        t, r = self.logs["radar_t"], self.logs["radar"]
        order = np.lexsort((t, r[:, 5]))
        t, r = t[order], r[order]
        valid = (r[:, 0] < 250) & (r[:, 0] > 0.5)
        t, r = t[valid], r[valid]
        breaks = (
            (np.diff(t) > 0.25)
            | (np.diff(r[:, 5]) != 0)
            | (np.abs(np.diff(r[:, 0])) > 4)
            | (np.abs(np.diff(r[:, 1])) > 1.5)
            | (r[1:, 6] > 0)
        )
        cuts = np.where(breaks)[0] + 1
        for a, b in zip(np.split(t, cuts), np.split(r, cuts)):
            if len(a) >= 6:
                yield a, b[:, 0], b[:, 1], b[:, 2]

    def label(self, i) -> RadarLabel:
        speed, path = self.speed[i], self.path[i]
        if speed < 3:
            return RadarLabel(UNSURE)
        leads, doubt = [], np.inf
        for x, y, rel, has_moved in self.targets[i]:
            if x > self.MAX_DISTANCE:
                continue
            center = np.interp(x, self.grid, path)
            if np.isnan(center):
                if has_moved and abs(y) < 4:
                    doubt = min(doubt, x)
                continue
            offset = abs(y - center)
            oncoming = rel + speed < -2
            if has_moved and not oncoming and offset < self.HALF_WIDTH:
                leads.append((x, -rel))
            elif offset < (self.MARGIN if has_moved else self.HALF_WIDTH):
                doubt = min(doubt, x)
        if leads and min(leads)[0] <= doubt + 3:
            return RadarLabel(LEAD, *min(leads))
        if np.isfinite(doubt) or np.isnan(path[int(self.MAX_DISTANCE // 5)]):
            return RadarLabel(UNSURE)
        return RadarLabel(CLEAR)
