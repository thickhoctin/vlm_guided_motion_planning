"""Vehicle tracking, distance and time-to-collision from a single camera."""

import math

import numpy as np

from .geometry import Camera, path_offset

# Rear width in metres as the detector boxes it (mirrors included).
CLASS_WIDTH_M = {3: 2.05, 4: 0.9, 6: 2.8, 8: 2.4}


def iou_matrix(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    lt = np.maximum(a[:, None, :2], b[None, :, :2])
    rb = np.minimum(a[:, None, 2:4], b[None, :, 2:4])
    inter = np.prod(np.clip(rb - lt, 0, None), axis=2)
    area_a = np.prod(a[:, 2:4] - a[:, :2], axis=1)
    area_b = np.prod(b[:, 2:4] - b[:, :2], axis=1)
    return inter / (area_a[:, None] + area_b[None] - inter + 1e-9)


class Track:
    """One vehicle.

    A Kalman filter follows log(box width) and its rate. The rate is the
    inverse time-to-collision, so TTC needs neither the vehicle's true size
    nor the camera calibration.
    """

    ACCEL_STD = 0.12  # change of the growth rate, 1/s per sqrt(s)
    PIXEL_STD = 1.3  # box width noise

    def __init__(self, det, t: float, camera: Camera):
        self.camera = camera
        self.box = np.array(det[:4], float)
        self.t = t
        self.last_seen = t
        self.first_seen = t
        self.score = float(det[4])
        self.class_votes = {int(det[5]): float(det[4])}
        self.hits = 1
        self._restart_filter()
        self.log_width_m = math.log(CLASS_WIDTH_M[int(det[5])])
        self.width_info = 1 / 0.10**2  # prior: 10% spread within a class
        self._refine_width()
        self.in_path = False
        self.in_path_since = t

    def _restart_filter(self):
        self.state = np.array([math.log(self._width()), 0.0])
        self.cov = np.diag([self._noise() ** 2, 0.25**2])
        self.outliers = 0
        self.cut_off = self.touches_side()

    def _width(self):
        return max(self.box[2] - self.box[0], 2.0)

    def _noise(self):
        return self.PIXEL_STD / self._width()

    @property
    def class_id(self):
        return max(self.class_votes, key=self.class_votes.get)

    def touches_side(self):
        x0, _, x1, _ = self.camera.road_crop()
        return self.box[0] < x0 + 10 or self.box[2] > x1 - 10

    def _refine_width(self):
        """Blend the class prior with the size implied by the road contact."""
        ground = self.camera.ground_distance(self.box[3])
        if ground is None or ground > 50 or self.touches_side():
            return
        implied = math.log(self._width() * ground / self.camera.focal_px)
        # Pitch wobble makes ground distance noisy, and errors persist from
        # frame to frame, so every observation gets little weight.
        sigma = 0.6 + ground / 25.0
        info = 1 / sigma**2
        implied = min(max(implied, self.log_width_m - 0.5), self.log_width_m + 0.5)
        self.log_width_m += info / (self.width_info + info) * (
            implied - self.log_width_m
        )
        self.width_info += info

    def predict(self, t: float):
        dt = t - self.t
        self.t = t
        if dt <= 0:
            return
        f = np.array([[1.0, dt], [0.0, 1.0]])
        q = self.ACCEL_STD**2 * np.array(
            [[dt**3 / 3, dt**2 / 2], [dt**2 / 2, dt]]
        )
        if self.touches_side():
            return  # leaving the view: hold the box instead of growing it
        old_width = math.exp(self.state[0])
        self.state = f @ self.state
        self.cov = f @ self.cov @ f.T + q
        scale = min(max(math.exp(self.state[0]) / old_width, 0.8), 1.25)
        center = (self.box[:2] + self.box[2:]) / 2
        half = (self.box[2:] - self.box[:2]) / 2 * scale
        self.box = np.concatenate([center - half, center + half])

    def update(self, det):
        self.box = np.array(det[:4], float)
        self.last_seen = self.t
        self.score = 0.7 * self.score + 0.3 * float(det[4])
        cls = int(det[5])
        self.class_votes[cls] = self.class_votes.get(cls, 0.0) + float(det[4])
        self.hits += 1
        if self.touches_side() or self.cut_off:
            # A cut-off box grows as the vehicle slides into view, which is
            # not approach. Start measuring once the whole vehicle is visible.
            self._restart_filter()
            return
        noise = self._noise() ** 2
        innovation = math.log(self._width()) - self.state[0]
        variance = self.cov[0, 0] + noise
        # Limit the pull of a single bad box to three sigma.
        limit = 3 * math.sqrt(variance)
        self.outliers = self.outliers + 1 if abs(innovation) > limit else 0
        if self.outliers >= 3:  # the box really changed, e.g. after occlusion
            self._restart_filter()
            return
        innovation = min(max(innovation, -limit), limit)
        gain = self.cov[:, 0] / variance
        self.state = self.state + gain * innovation
        self.cov = self.cov - np.outer(gain, self.cov[0])
        self._refine_width()

    @property
    def visible(self):
        """Detected in the current frame, not only predicted."""
        return self.last_seen == self.t

    @property
    def camera_distance_m(self):
        return self.camera.focal_px * math.exp(self.log_width_m - self.state[0])

    @property
    def distance_m(self):
        """Gap from the front bumper."""
        return max(self.camera_distance_m - self.camera.bumper_offset_m, 0.1)

    @property
    def closing_mps(self):
        return self.camera_distance_m * self.state[1]

    @property
    def growth_std(self):
        return math.sqrt(max(self.cov[1, 1], 0.0))

    @property
    def ttc_s(self):
        """Seconds until the bumper reaches the vehicle at constant speeds."""
        return self.distance_m / self.closing_mps if self.closing_mps > 0.2 else math.inf

    def lane_offset_m(self, curvature: float):
        """Metres between the vehicle's centre and the ego path."""
        z = self.camera_distance_m
        u = (self.box[0] + self.box[2]) / 2
        return self.camera.lateral_offset(u, z) - path_offset(z, curvature)


class Tracker:
    def __init__(self, camera: Camera, new_score=0.45, keep_score=0.25, max_gap_s=0.5):
        self.camera = camera
        self.new_score = new_score
        self.keep_score = keep_score
        self.max_gap_s = max_gap_s
        self.tracks: list[Track] = []

    def step(self, detections: np.ndarray, t: float):
        for track in self.tracks:
            track.predict(t)
        dets = detections[detections[:, 4] >= self.keep_score]
        # Shadows across the road can look like a very wide, flat vehicle.
        aspect = (dets[:, 2] - dets[:, 0]) / np.maximum(dets[:, 3] - dets[:, 1], 1)
        dets = suppress(dets[aspect < 3.5])
        used = set()
        if self.tracks and len(dets):
            overlap = iou_matrix(np.array([k.box for k in self.tracks]), dets)
            while True:
                i, j = np.unravel_index(overlap.argmax(), overlap.shape)
                if overlap[i, j] < 0.25:
                    break
                self.tracks[i].update(dets[j])
                used.add(int(j))
                overlap[i] = -1
                overlap[:, j] = -1
        self.tracks = [
            k for k in self.tracks if t - k.last_seen <= self.max_gap_s
        ]
        for j, det in enumerate(dets):
            if j not in used and det[4] >= self.new_score:
                self.tracks.append(Track(det, t, self.camera))
        return self.tracks


def suppress(dets: np.ndarray, threshold=0.7):
    """Drop duplicate boxes, such as one vehicle seen as both car and truck."""
    keep = []
    dets = dets[np.argsort(-dets[:, 4])]
    for det in dets:
        if not keep or iou_matrix(det[None], np.array(keep)).max() < threshold:
            keep.append(det)
    return np.array(keep).reshape(-1, 6)
