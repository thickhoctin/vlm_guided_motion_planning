"""Pick the lead vehicle and decide when to warn."""

import math
from dataclasses import dataclass

from .geometry import Camera
from .tracker import Track, Tracker


@dataclass(frozen=True)
class WarningConfig:
    # Lane check: a vehicle enters the path inside ``enter_m`` of its centre
    # line and leaves beyond ``leave_m``.
    enter_m: float = 1.2
    leave_m: float = 1.6
    max_distance_m: float = 80.0
    # Warning
    ttc_s: float = 3.0
    clear_ttc_s: float = 4.0
    confirm_frames: int = 3
    min_growth_sigma: float = 2.0
    min_ego_speed_mps: float = 3.0
    min_closing_mps: float = 1.5
    min_score: float = 0.5  # smoothed detector confidence
    min_in_path_s: float = 0.3
    # Cars sweep sideways through the view in a junction turn.
    max_yaw_rate_rps: float = 0.2
    # Closing faster than this above ego speed is oncoming traffic or a box
    # that changed size because the vehicle was partly hidden.
    max_closing_margin_mps: float = 3.0


@dataclass(frozen=True)
class Output:
    lead: Track | None
    warn: bool


class ForwardWarning:
    def __init__(self, camera: Camera, config: WarningConfig = WarningConfig()):
        self.config = config
        self.tracker = Tracker(camera)
        self._count = 0
        self._warn = False
        self._lead = None

    def step(self, detections, t, ego_speed_mps=None, yaw_rate_rps=None) -> Output:
        """Advance one frame.

        Speed and yaw rate (positive to the right) are optional. Without them
        the ego path is taken as straight and warnings have no speed gate.
        """
        cfg = self.config
        curvature = 0.0
        if yaw_rate_rps is not None and ego_speed_mps and ego_speed_mps > 3.0:
            curvature = min(max(yaw_rate_rps / ego_speed_mps, -0.05), 0.05)

        lead = None
        for track in self.tracker.step(detections, t):
            limit = cfg.leave_m if track.in_path else cfg.enter_m
            inside = abs(track.lane_offset_m(curvature)) < limit
            if inside and not track.in_path:
                track.in_path_since = t
            track.in_path = inside
            if (
                track.in_path
                and track.hits >= 2
                and track.distance_m < cfg.max_distance_m
                and (lead is None or track.distance_m < lead.distance_m)
            ):
                lead = track

        if lead is not self._lead:
            self._count = 0
            self._warn = False
            self._lead = lead
        self._warn = self._decide(lead, t, ego_speed_mps, yaw_rate_rps)
        return Output(lead, self._warn)

    def _decide(self, lead, t, ego_speed_mps, yaw_rate_rps):
        cfg = self.config
        if lead is None:
            return False
        if ego_speed_mps is not None and ego_speed_mps < cfg.min_ego_speed_mps:
            self._count = 0
            return False
        if yaw_rate_rps is not None and abs(yaw_rate_rps) > cfg.max_yaw_rate_rps:
            self._count = 0
            return False
        max_closing = math.inf
        if ego_speed_mps is not None:
            max_closing = ego_speed_mps + cfg.max_closing_margin_mps
        limit = cfg.clear_ttc_s if self._warn else cfg.ttc_s
        danger = (
            lead.ttc_s < limit
            and lead.score > cfg.min_score
            and (lead.visible or self._warn)
            and t - lead.in_path_since >= cfg.min_in_path_s
            and cfg.min_closing_mps < lead.closing_mps < max_closing
            and lead.state[1] > cfg.min_growth_sigma * lead.growth_std
        )
        self._count = self._count + 1 if danger else 0
        return danger and (self._warn or self._count >= cfg.confirm_frames)


def time_gap_s(distance_m, ego_speed_mps):
    """Following gap in seconds, or infinity when nearly stopped."""
    return distance_m / ego_speed_mps if ego_speed_mps > 1.0 else math.inf
