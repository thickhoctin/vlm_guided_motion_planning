from pathlib import Path
import time
import json
import os

from scripts.dashboard_stream import read_rgb_snapshot
from scripts.vlm_decision import (
    load_qwen,
    infer_frame,
)


def follow_rgb(run_dir: Path):
    rgb_path = run_dir / "latest_rgb.bin"
    done_path = run_dir / "producer_done"
    last_frame_id = -1

    while True:
        # Read the latest RGB snapshot
        try:
            snapshot = read_rgb_snapshot(rgb_path)
        except FileNotFoundError:
            if done_path.exists():
                print("[QWEN] Producer finished; no RGB frames",
                    flush=True,)
                return
            time.sleep(0.05)
            continue
        # Ignore missing snapshots
        # and frames we have already processed
        if snapshot["frame_id"] <= last_frame_id:
            if done_path.exists():
                print(
                    f"[QWEN] RGB stream complete "
                    f"last_frame={last_frame_id}",
                    flush=True,
                )
                return
            time.sleep(0.05)
            continue
        # Print frame_id, timestamp,
        # width and height
        print(
            f"frame_id={snapshot['frame_id']} "
            f"timestamp={snapshot['timestamp_s']:.3f} "
            f"width={snapshot['width']} "
            f"height={snapshot['height']}"
        )
        last_frame_id = snapshot["frame_id"]
        yield snapshot
        time.sleep(0.05)

def snapshot_to_rgb(snapshot: dict):
    width = snapshot["width"]
    height = snapshot["height"]
    bgra = snapshot["bgra"]
    if len(bgra) != width * height * 4:
        raise ValueError("Invalid BGRA buffer length")
    from PIL import Image
    rgb = Image.frombytes(
        "RGBA", (width, height), bgra, "raw", "BGRA"
    ).convert("RGB")
    return rgb

def warmup_qwen(model, processor, rgb_image, runs=2):
    # TODO 1: Execute infer_frame() runs times
    latency = 0
    for _ in range(runs):
        raw = infer_frame(model, processor, rgb_image)
        latency += raw['generation_seconds']
    # TODO 2: Record generation latency for each run
    print(f"[WARM UP]: {latency}s")
    

def run_qwen_live(run_dir: Path, model_id: str):
    ready_path = run_dir / "qwen_ready"
    ready_path.unlink(missing_ok=True)
    # Load Qwen once
    model, processor = load_qwen(model_id)
    from PIL import Image
    warmup_image = Image.new("RGB", (640, 360), (128, 128, 128))
    warmup_qwen(model, processor,warmup_image, runs=2)
    ready_path.touch()
    print("[QWEN READY]", flush=True)
    for snapshot in follow_rgb(run_dir):
        rgb_image = snapshot_to_rgb(snapshot)
        output = infer_frame(model, processor, rgb_image)
        payload = {
            "frame_id": snapshot["frame_id"],
            "capture_sim_time_s": snapshot["timestamp_s"],
            "completed_wall_time_s": time.time(),
            "decision": output["decision"],
            "raw_output": output["raw_output"],
            "tokens": output["tokens"],
            "preprocess_seconds": output["preprocess_seconds"],
            "generation_seconds": output["generation_seconds"],
            "control_applied": False,
        }
        write_qwen_prediction(run_dir=run_dir, payload=payload)
        print(
            f"[QWEN] frame={snapshot['frame_id']} "
            f"sim_time={snapshot['timestamp_s']:.3f}s "
            f"visible={output['decision']['vehicle_visible']} "
            f"tokens={output['tokens']}"
            f"ahead={output['decision']['vehicle_ahead']} "
            f"generation={output['generation_seconds']:.3f}s",
            flush=True,
        )
        
def write_qwen_prediction(run_dir:Path, payload:dict)-> None:
    latest = run_dir/ "latest_qwen.json"
    temp = run_dir / f".latest_qwen.{os.getpid()}.tmp"
    temp.write_text(
        json.dumps(payload, indent=2, allow_nan=False),
        encoding="utf-8",
    )
    os.replace(temp, latest)