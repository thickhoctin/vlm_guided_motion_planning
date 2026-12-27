"""Checks on synthetic traffic with known distance and speed."""

import math

import numpy as np
import pytest

from forward_warning.comma2k19 import SegmentId
from forward_warning.geometry import Camera
from forward_warning.tracker import suppress
from forward_warning.warning import ForwardWarning

CAMERA = Camera(1164, 874, 910.0, center_u=600.0, horizon_v=380.0)
CAR = 3


def box(distance_m, right_m=0.0, width_m=2.05, score=0.9):
    """Box of a car whose rear is distance_m from the front bumper."""
    z = distance_m + CAMERA.bumper_offset_m
    u = CAMERA.center_u + CAMERA.focal_px * right_m / z
    w = CAMERA.focal_px * width_m / z
    bottom = CAMERA.horizon_v + CAMERA.focal_px * CAMERA.height_m / z
    return [u - w / 2, bottom - 0.8 * w, u + w / 2, bottom, score, CAR]


def drive(distance, right=lambda t: 0.0, speed=20.0, yaw=0.0, seconds=6.0, noise=0.0):
    rng = np.random.default_rng(0)
    system = ForwardWarning(CAMERA)
    log = []
    for t in np.arange(0, seconds, 0.1):
        d = distance(t)
        if d < 1:
            break
        det = np.array([box(d, right(t))], np.float32)
        det[:, :4] += rng.normal(0, noise, (1, 4))
        log.append((t, d, system.step(det, t, speed, yaw)))
    return log


def test_distance_and_ttc_match_the_truth():
    _, d, out = drive(lambda t: 60 - 8 * t, seconds=3)[-1]
    assert out.lead.distance_m == pytest.approx(d, rel=0.05)
    assert out.lead.ttc_s == pytest.approx(d / 8, rel=0.1)


def test_warns_before_impact():
    warned = [(d / 8) for _, d, out in drive(lambda t: 50 - 8 * t, noise=0.7) if out.warn]
    assert warned and 2.0 < warned[0] < 3.6


def test_steady_following_is_silent():
    assert not any(o.warn for *_, o in drive(lambda t: 15.0, noise=0.7, seconds=30))


def test_car_in_next_lane_is_ignored():
    log = drive(lambda t: 50 - 8 * t, right=lambda t: 3.6)
    assert all(o.lead is None and not o.warn for *_, o in log)


def test_curve_moves_the_lane():
    # Turning right with a 400 m radius: at 40 m the lane is 2 m to the right.
    follow = drive(lambda t: 38.3, right=lambda t: 2.0, yaw=20 / 400)
    assert follow[-1][2].lead is not None
    straight = drive(lambda t: 38.3, right=lambda t: 2.0)
    assert straight[-1][2].lead is None


def test_no_warning_when_nearly_stopped():
    assert not any(o.warn for *_, o in drive(lambda t: 8 - 2 * t, speed=2.0))


def test_flat_shadow_is_not_a_vehicle():
    system = ForwardWarning(CAMERA)
    shadow = np.array([[160, 480, 1030, 620, 0.9, CAR]], np.float32)
    assert all(system.step(shadow, k / 10, 20.0).lead is None for k in range(10))


def test_empty_frames_and_lost_vehicle():
    system = ForwardWarning(CAMERA)
    none = np.empty((0, 6), np.float32)
    assert system.step(none, 0.0, 20.0).lead is None
    for k in range(1, 6):
        system.step(np.array([box(30)], np.float32), k / 10, 20.0)
    for k in range(6, 20):
        out = system.step(none, k / 10, 20.0)
    assert out.lead is None


def test_duplicate_boxes_are_merged():
    twice = np.array([box(30), box(30, score=0.6)], np.float32)
    assert len(suppress(twice)) == 1


def test_works_without_speed_or_gyro():
    system = ForwardWarning(CAMERA)
    outs = [
        system.step(np.array([box(40 - 10 * t)], np.float32), t)
        for t in np.arange(0, 3.5, 0.1)
    ]
    assert outs[-1].warn and math.isfinite(outs[-1].lead.ttc_s)


def test_segment_names():
    seg = SegmentId.parse("2/b0c9|2018-09-21--09-50-40/35")
    assert (seg.chunk, seg.number) == (2, 35)


def test_car_sliding_into_view_is_not_closing_in():
    """An overtaking car grows at the image edge without getting closer."""
    system = ForwardWarning(CAMERA)
    x0, *_ = CAMERA.road_crop()
    for k in range(40):
        right = x0 - 60 + 12 * k  # slides in from the left, 125 px wide
        if right < x0 + 10:
            continue
        det = np.array([[max(right - 125, x0), 375, right, 458, 0.9, CAR]], np.float32)
        out = system.step(det, k / 10, 26.0)
        assert not out.warn
