"""Stoping decision logic"""


"""Pure stopping-decision helpers for CARLA driving."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class StopThresholds:
    buffer_m: float
    stable_speed_mps: float
    error_tolerance_m: float


def should_capture_stop(
    vehicle_moved: bool,
    speed_mps: float,
    remaining_m: float,
    target_speed_mps: float,
    *,
    thresholds: StopThresholds,
) -> bool:
    """Check whether a vehicle is slow enough and close enough to stop."""
    return (
        vehicle_moved
        and math.isfinite(speed_mps)
        and math.isfinite(remaining_m)
        and math.isfinite(target_speed_mps)
        and speed_mps < thresholds.stable_speed_mps
        and abs(remaining_m - thresholds.buffer_m)
            <= thresholds.error_tolerance_m
        and 0.0 <= target_speed_mps <= 0.5
    )


def next_stop_streak(
    streak: int,
    speed_mps: float,
    target_speed_mps: float,
    remaining_m: float,
    vehicle_moved: bool,
    *,
    thresholds: StopThresholds,
) -> int:
    """Count consecutive ticks that satisfy the stable-stop condition."""
    in_stop_zone = (
        vehicle_moved
        and target_speed_mps <= thresholds.stable_speed_mps
        and remaining_m <= thresholds.buffer_m + 1.0
    )

    if in_stop_zone and speed_mps < thresholds.stable_speed_mps:
        return streak + 1

    return 0


def should_start_terminal_brake(
    vehicle_moved: bool,
    target_speed_mps: float,
    remaining_m: float,
    *,
    thresholds: StopThresholds,
) -> bool:
    """Decide whether the terminal-braking experiment should begin."""
    if not math.isfinite(target_speed_mps) or target_speed_mps < 0.0:
        return False

    if not math.isfinite(remaining_m) or remaining_m < 0.0:
        return False

    return (
        vehicle_moved
        and target_speed_mps <= thresholds.stable_speed_mps
        and remaining_m <= thresholds.buffer_m + 1.5
    )
