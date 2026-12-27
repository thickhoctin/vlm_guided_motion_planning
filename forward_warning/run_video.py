"""Run the car-ahead warning on any forward-facing driving video.

    python -m forward_warning.run_video drive.mp4 --out warned.mp4 --hfov 65 --horizon 0.45

--hfov     horizontal field of view of the camera in degrees
--horizon  height of the horizon as a fraction of the image (0 top, 1 bottom)
--center   where the road ahead vanishes, as a fraction of the image width
"""

import argparse
import math
import time

import cv2
import numpy as np

from .detector import VehicleDetector
from .geometry import Camera
from .overlay import draw
from .warning import ForwardWarning, WarningConfig


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("video")
    parser.add_argument("--out", default="warned.mp4")
    parser.add_argument("--hfov", type=float, default=65.0)
    parser.add_argument("--horizon", type=float, default=0.5)
    parser.add_argument("--center", type=float, default=0.5)
    parser.add_argument("--camera-height", type=float, default=1.35)
    parser.add_argument("--speed", type=float, help="constant ego speed in km/h, if known")
    parser.add_argument("--rate", type=float, default=10.0, help="processed frames per second")
    args = parser.parse_args()

    video = cv2.VideoCapture(args.video)
    if not video.isOpened():
        raise SystemExit(f"Cannot open {args.video}")
    fps = video.get(cv2.CAP_PROP_FPS) or 30.0
    width = int(video.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(video.get(cv2.CAP_PROP_FRAME_HEIGHT))
    camera = Camera(
        width, height,
        focal_px=width / 2 / math.tan(math.radians(args.hfov) / 2),
        center_u=args.center * width,
        horizon_v=args.horizon * height,
        height_m=args.camera_height,
    )
    detector = VehicleDetector()
    pipeline = ForwardWarning(camera, WarningConfig())
    speed = args.speed / 3.6 if args.speed else None
    step = max(round(fps / args.rate), 1)
    writer = cv2.VideoWriter(
        args.out, cv2.VideoWriter_fourcc(*"mp4v"), fps / step, (width, height)
    )
    latencies, was_warning, index = [], False, 0
    while video.grab():
        if index % step == 0:
            frame = video.retrieve()[1]
            start = time.perf_counter()
            output = pipeline.step(
                detector(frame, camera.road_crop()), index / fps, speed
            )
            latencies.append(time.perf_counter() - start)
            if output.warn and not was_warning:
                print(f"{index / fps:7.1f} s  WARNING, {output.lead.distance_m:.0f} m, "
                      f"impact in {output.lead.ttc_s:.1f} s")
            was_warning = output.warn
            writer.write(draw(frame, camera, output, speed))
        index += 1
    writer.release()
    if latencies:
        print(f"{len(latencies)} frames on {detector.provider}: "
              f"median {1000 * np.median(latencies):.0f} ms per frame")


if __name__ == "__main__":
    main()
