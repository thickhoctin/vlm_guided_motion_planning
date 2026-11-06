
"""Qwen decision replay and CARLA demo-route selection.

This module does not load a VLM or control a vehicle.
"""

import json
from pathlib import Path


VALID_MANEUVERS = {"KEEP_LANE", "STOP"}


def load_vlm_maneuver(path: str) -> str:
    """Read a recorded VLM maneuver, defaulting to STOP on errors."""

    try:
        record = json.loads(
            Path(path).read_text(encoding="utf-8")
        )

        decision = record["decision"]

        if decision["valid"] is not True:
            return "STOP"

        maneuver = decision["maneuver"]

        if maneuver not in VALID_MANEUVERS:
            return "STOP"

        return maneuver

    except (OSError, ValueError, KeyError, TypeError):
        return "STOP"


def select_demo_route(
    reference: list,
    maneuver: str,
    obstacle_present: bool,
    *,
    stop_endpoint_index: int,
) -> tuple[list, str]:
    """Choose the short-route demo behavior."""

    if len(reference) < 12:
        raise ValueError("Route too short for demo")

    if maneuver not in VALID_MANEUVERS:
        raise ValueError("Unknown maneuver")

    if obstacle_present and maneuver == "KEEP_LANE":
        return (
            reference[:stop_endpoint_index + 1],
            "ORACLE_OBSTACLE_GUARD",
        )

    if maneuver == "STOP":
        return (
            reference[:stop_endpoint_index + 1],
            "VLM_STOP",
        )

    return reference, "VLM_KEEP_LANE"
