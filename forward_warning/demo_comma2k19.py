"""Render comma2k19 clips with the warning and the radar distance side by side.

    python -m forward_warning.demo_comma2k19 clips.txt --out demo.mp4

Lines are ``chunk/route/segment first_frame last_frame``, optionally followed
by a caption. Needs ffmpeg. Fetch the segments with forward_warning.evaluate
first, using a split file that contains them.
"""

import argparse
import subprocess
from pathlib import Path

import cv2
import numpy as np

from .comma2k19 import LEAD, WIDTH, RadarReference, SegmentId, yaw_rate
from .detector import VehicleDetector
from .evaluate import FRAME_STEP, camera_for
from .overlay import FONT, WHITE, draw
from .warning import ForwardWarning

WARM_UP = 30  # frames processed before the clip starts
OUT_HEIGHT = 654  # the bonnet at the bottom of the frame is cut off


def render(segment, first, last, caption, root, detector):
    folder = segment.folder(root)
    camera = camera_for(folder)
    radar = RadarReference(folder)
    yaw = yaw_rate(folder, radar.frame_t)
    pipeline = ForwardWarning(camera)
    video = cv2.VideoCapture(str(folder / "video.hevc"))
    output, note = None, None
    for i in range(min(last, len(radar.frame_t))):
        if not video.grab():
            return
        if i < first - WARM_UP:
            continue
        frame = video.retrieve()[1]
        if output is None or i % FRAME_STEP == 0:
            output = pipeline.step(
                detector(frame, camera.road_crop()), radar.frame_t[i], radar.speed[i], yaw[i]
            )
            label = radar.label(i)
            note = f"Radar {label.distance_m:.0f} m" if label.kind == LEAD else "Radar --"
        if i < first:
            continue
        curvature = yaw[i] / max(radar.speed[i], 3.0)
        image = draw(frame, camera, output, radar.speed[i], curvature, note)[:OUT_HEIGHT]
        if caption:
            (w, h), _ = cv2.getTextSize(caption, FONT, 0.8, 1)
            y = OUT_HEIGHT - 24
            cv2.rectangle(image, (18, y - h - 12), (18 + w + 24, y + 12), (32, 28, 26), -1)
            cv2.putText(image, caption, (30, y), FONT, 0.8, WHITE, 1, cv2.LINE_AA)
        yield image


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("clips")
    parser.add_argument("--data", default="data/comma2k19")
    parser.add_argument("--out", default="demo.mp4")
    args = parser.parse_args()

    detector = VehicleDetector()
    writer = subprocess.Popen(
        ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24",
         "-s", f"{WIDTH}x{OUT_HEIGHT}", "-r", "20", "-i", "-", "-c:v", "libx264",
         "-crf", "21", "-pix_fmt", "yuv420p", "-movflags", "+faststart", args.out],
        stdin=subprocess.PIPE,
    )
    for line in Path(args.clips).read_text().splitlines():
        if line.strip() and not line.startswith("#"):
            name, first, last, *caption = line.split(maxsplit=3)
            for image in render(
                SegmentId.parse(name), int(first), int(last),
                caption[0] if caption else "", args.data, detector,
            ):
                writer.stdin.write(np.ascontiguousarray(image).tobytes())
    writer.stdin.close()
    if writer.wait():
        raise SystemExit("ffmpeg failed")


if __name__ == "__main__":
    main()
