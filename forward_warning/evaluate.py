"""Score the camera warning against the car's own radar on comma2k19.

    python -m forward_warning.evaluate forward_warning/splits/test_random.txt
    python -m forward_warning.evaluate forward_warning/splits/test_closing.txt

Each line of a split file is ``chunk/route/segment first_frame last_frame``.
The first run downloads about 40 MB of video per segment and caches it.
"""

import argparse
import json
import pickle
import time
from collections import defaultdict
from multiprocessing import Pool
from pathlib import Path

import cv2
import numpy as np

from .comma2k19 import (
    CLEAR, FOCAL_PX, HEIGHT, LEAD, UNSURE, WIDTH,
    Archive, RadarReference, SegmentId, mount_angles, yaw_rate,
)
from .detector import VehicleDetector, download_model
from .geometry import Camera
from .warning import ForwardWarning, WarningConfig

SCORED_RANGE_M = 60.0
FRAME_STEP = 2  # 20 fps video, processed at 10 Hz


def read_split(path):
    clips = []
    for line in Path(path).read_text().splitlines():
        if line.strip() and not line.startswith("#"):
            name, first, last = line.split()
            clips.append((SegmentId.parse(name), int(first), int(last)))
    return clips


def camera_for(folder):
    yaw, pitch = mount_angles(Path(folder).parent)
    return Camera(
        WIDTH, HEIGHT, FOCAL_PX,
        center_u=WIDTH / 2 + FOCAL_PX * yaw,
        horizon_v=HEIGHT / 2 + FOCAL_PX * pitch,
    )


def cache_path(clip, root):
    segment, first, last = clip
    return segment.folder(root) / f"detections_{first}_{last}.pkl"


def detect_clip(job):
    clip, root = job
    target = cache_path(clip, root)
    if target.exists():
        return
    segment, first, last = clip
    folder = segment.folder(root)
    crop = camera_for(folder).road_crop()
    detector = VehicleDetector(threads=1)
    video = cv2.VideoCapture(str(folder / "video.hevc"))
    found = {}
    for i in range(last):
        if not video.grab():
            break
        if i >= first and i % FRAME_STEP == 0:
            found[i] = detector(video.retrieve()[1], crop)
    target.write_bytes(pickle.dumps(found))


def run_clip(job):
    """Replay cached detections through the tracker, lane check and warning."""
    clip, root, config, straight = job
    segment, *_ = clip
    folder = segment.folder(root)
    detections = pickle.loads(cache_path(clip, root).read_bytes())
    radar = RadarReference(folder)
    yaw = yaw_rate(folder, radar.frame_t)
    pipeline = ForwardWarning(camera_for(folder), config)
    rows = []
    for i in sorted(k for k in detections if k < len(radar.frame_t)):
        out = pipeline.step(
            detections[i], radar.frame_t[i], radar.speed[i],
            None if straight else yaw[i],
        )
        label = radar.label(i)
        lead = out.lead
        rows.append(
            dict(
                frame=i, t=radar.frame_t[i], speed=radar.speed[i],
                kind=label.kind, radar_m=label.distance_m,
                radar_closing=label.closing_mps, radar_ttc=label.ttc_s,
                lead=lead is not None,
                camera_m=lead.distance_m if lead else np.nan,
                camera_closing=lead.closing_mps if lead else np.nan,
                camera_ttc=lead.ttc_s if lead else np.inf,
                warn=out.warn,
            )
        )
    return clip, rows


def episodes(mask, t, gap=1.0, shortest=1):
    index = np.where(mask)[0]
    if not len(index):
        return []
    parts = np.split(index, np.where(np.diff(t[index]) > gap)[0] + 1)
    return [p for p in parts if len(p) >= shortest]


def column(rows, name):
    return np.array([r[name] for r in rows])


def score_lead(rows):
    """Is there a vehicle in the lane within 60 m, and how far away is it?

    Clear means that the radar shows nothing in the path for 80 m. The 20 m
    between the two keeps distance errors at the edge from counting as misses.
    """
    kind, seen = column(rows, "kind"), column(rows, "lead")
    radar, camera = column(rows, "radar_m"), column(rows, "camera_m")
    present = (kind == LEAD) & (radar <= SCORED_RANGE_M)
    clear = kind == CLEAR
    # The same vehicle: the two distances agree to 40% or 5 m.
    same = seen & (np.abs(camera - radar) < np.maximum(5, 0.4 * radar))
    good = present & same
    false = clear & seen & (camera <= SCORED_RANGE_M)
    error = np.abs(camera - radar)[good] / radar[good]
    closing = np.abs(column(rows, "camera_closing") - column(rows, "radar_closing"))
    by_range = {}
    for low in range(0, 80, 20):
        band = (kind == LEAD) & (radar >= low) & (radar < low + 20)
        by_range[f"{low}-{low + 20} m"] = {
            "frames": int(band.sum()),
            "found": float((band & same).sum() / max(band.sum(), 1)),
        }
    return {
        "frames_with_lead": int(present.sum()),
        "frames_clear": int(clear.sum()),
        "frames_not_scored": int(len(rows) - present.sum() - clear.sum()),
        "recall": float(good.sum() / max(present.sum(), 1)),
        "clear_frames_wrongly_flagged": float(false.sum() / max(clear.sum(), 1)),
        "precision": float(good.sum() / max(good.sum() + false.sum(), 1)),
        "distance_error_median": float(np.median(error)) if good.any() else None,
        "distance_error_p90": float(np.percentile(error, 90)) if good.any() else None,
        "closing_speed_error_median_mps": float(np.median(closing[good])) if good.any() else None,
        "by_range": by_range,
    }


def score_warnings(results, event_ttc=3.0, false_ttc=4.5):
    """Compare warnings with radar episodes of time-to-collision < event_ttc."""
    hits, margins, listing, seconds = [], [], [], 0.0
    counts = defaultdict(int)
    for clip, rows in results:
        t, warn = column(rows, "t"), column(rows, "warn")
        ttc, kind = column(rows, "radar_ttc"), column(rows, "kind")
        seconds += t[-1] - t[0]
        name = f"{clip[0].chunk}/{clip[0].route}/{clip[0].number}"
        for ep in episodes(ttc < event_ttc, t, shortest=2):
            window = (t >= t[ep[0]] - 2) & (t <= t[ep[-1]] + 0.3)
            fired = t[window & warn]
            hits.append(len(fired) > 0)
            if len(fired):
                margins.append(t[ep[0]] - fired[0])
            listing.append(
                dict(type="event", clip=name, frame=rows[ep[0]]["frame"],
                     min_radar_ttc=float(ttc[ep].min()), warned=bool(len(fired)))
            )
        for ep in episodes(warn, t):
            window = (t >= t[ep[0]] - 1) & (t <= t[ep[-1]] + 1.5)
            closest = float(ttc[window].min())
            if closest <= false_ttc:
                verdict = "confirmed"
            elif (kind[window] == UNSURE).mean() > 0.5:
                verdict = "radar_unsure"
            else:
                verdict = "false"
            counts[verdict] += 1
            listing.append(
                dict(type="warning", clip=name, frame=rows[ep[0]]["frame"],
                     verdict=verdict, min_radar_ttc=closest,
                     camera_ttc=float(rows[ep[0]]["camera_ttc"]))
            )
    return {
        "minutes": seconds / 60,
        "events": len(hits),
        "events_warned": int(sum(hits)),
        "median_lead_time_s": float(np.median(margins)) if margins else None,
        "warnings": int(sum(counts.values())),
        **{f"warnings_{k}": counts[k] for k in ("confirmed", "radar_unsure", "false")},
    }, listing


def fetch(job):
    chunk, segments, root = job
    archive = Archive(chunk)
    for segment in segments:
        archive.fetch(segment, root)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("split", nargs="+")
    parser.add_argument("--data", default="data/comma2k19")
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--straight", action="store_true", help="ignore the gyro")
    parser.add_argument("--json", help="write results here")
    args = parser.parse_args()

    clips = [clip for path in args.split for clip in read_split(path)]
    download_model()
    by_chunk = defaultdict(set)
    for segment, *_ in clips:
        if not (segment.folder(args.data) / "video.hevc").exists():
            by_chunk[segment.chunk].add(segment)
    with Pool(args.workers) as pool:
        pool.map(fetch, [(c, sorted(s, key=str), args.data) for c, s in by_chunk.items()], 1)
        start = time.time()
        pool.map(detect_clip, [(clip, args.data) for clip in clips], 1)
        print(f"Detection: {time.time() - start:.0f} s")
        results = pool.map(
            run_clip, [(c, args.data, WarningConfig(), args.straight) for c in clips], 1
        )
    lead = score_lead([row for _, rows in results for row in rows])
    warnings, listing = score_warnings(results)
    report = {"clips": len(clips), "lead_vehicle": lead, "warnings": warnings}
    print(json.dumps(report, indent=2))
    if args.json:
        Path(args.json).write_text(json.dumps({**report, "listing": listing}, indent=1))


if __name__ == "__main__":
    main()
