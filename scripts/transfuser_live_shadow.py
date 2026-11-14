from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import time
from typing import Any
from scripts.transfuser_offline_infer import TARGET_DISTANCES_M

class ManifestTail:
    """Consume complete JSONL lines and return the newest unprocessed record.

    The recorder appends each manifest row only after both images are saved.
    If several rows arrive while inference is busy, old rows are discarded.
    """
    def __init__(self, manifest: Path):
        self.manifest = Path(manifest)
        self.offset = 0

    # reads record added since the previous call and return the newest record plus how
    # many older record is skipped
    def poll_newest(self) -> tuple[dict[str, Any] | None, int]:
        if not self.manifest.is_file():
            return None, 0
        count = 0
        newest = None
        with self.manifest.open("r", encoding="utf-8", newline="") as file:
            file.seek(self.offset)
            while True:
                start = file.tell()
                line = file.readline()
                if not line:
                    break
                # Never consume an incomplete appended line
                if not line.endswith("\n"):
                    file.seek(start)
                    break
                if not line.strip():
                    continue
                item = json.loads(line)
                if not isinstance(item, dict):
                    raise ValueError("Manifest record must be a JSON object")
                newest = item
                count += 1
            self.offset = file.tell()
        return newest, max(0, count - 1)

def write_prediction(run_dir: Path, payload: dict[str, Any]) -> None:
    run_dir = Path(run_dir)
    with(run_dir / "predictions.jsonl").open("a", encoding="utf-8") as file:
        file.write(json.dumps(payload, allow_nan=False) + "\n")
        file.flush()
    latest = run_dir / "latest_prediction.json"
    temporary = run_dir / f".latest_prediction.{os.getpid()}.tmp"
    temporary.write_text(json.dumps(payload, indent=2, allow_nan=False), encoding="utf-8")
    os.replace(temporary, latest)

def load_policy(checkpoint: Path, device:str):
    import torch
    from scripts.transfuser_offline_infer import verify_model_contract
    from py123d_garage.common.config_help import load_evaluation_config
    from py123d_garage.config.schema.evaluation.open_loop_config import OpenLoopBenchmarkConfig
    from py123d_garage.evaluation.help.policy_building import build_evaluation_policy

    if not checkpoint.is_file():
        raise FileNotFoundError(checkpoint)
    if not (checkpoint.parent / "config.yaml").is_file():
        raise FileNotFoundError(f"Missing config.yaml beside {checkpoint}")
    if device == "cuda" and not torch.cuda.is_available():
        raise RuntimeError("Requested CUDA but none is available")

    cfg = load_evaluation_config(
        OpenLoopBenchmarkConfig,
        "evaluate_open_loop",
        args=[f"policy_config.evaluation_checkpoint_files=[{checkpoint.resolve()}]"],
    )
    policy = build_evaluation_policy(cfg.policy_config)
    width, height = verify_model_contract(policy)
    policy.to(device).eval()

    times_s = [float(t) / 1_000_000 for t in policy.policy_config.trajectory_offsets_us]
    print(
        f"[TF LIVE] model ready; device={device}; image={width}x{height}; "
        f"future_poses={len(times_s)}",
        flush=True,
    )
    return policy, (width, height), times_s

def predict_record(
    *, policy, record: dict[str, Any], run_dir:Path,
    image_size: tuple[int, int], times_s: list[float], device:str,
) -> dict[str, Any]:
    import torch
    from scripts.transfuser_offline_infer import make_tensor

    width, height = image_size
    features, navigation =  make_tensor(run_dir, record, width, height)
    if device == "cuda":
        torch.cuda.synchronize()
    started_wall_s = time.time()
    start = time.perf_counter()
    with torch.inference_mode():
        with torch.autocast(device_type="cuda", dtype=torch.float16, enabled=device == "cuda"):
            prediction = policy(features.to(device), navigation.to(device))
    if device == "cuda":
        torch.cuda.synchronize()
    inference_s = time.perf_counter() - start
    poses = prediction.ego_trajectory_se2[0].detach().float().cpu()
    if poses.ndim != 2 or poses.shape != (len(times_s), 3) or not bool(torch.isfinite(poses).all()):
        raise RuntimeError("Invalid predicted trajectory: expected finite [64, 3] output")
    return {
        "frame_id": int(record["frame_id"]),
        "capture_sim_time_s": float(record["timestamp_s"]),
        "ego_rear_axle_carla_world_xy_m": record["ego_rear_axle_carla_world_xy_m"],
        "ego_yaw_carla_deg": float(record["ego_yaw_carla_deg"]),
        "inference_started_wall_s": started_wall_s,
        "inference_finished_wall_s": time.time(),
        "inference_wall_s": inference_s,
        "time_s": times_s,
        "poses_ego_forward_left_yaw_rad": poses.tolist(),
        "model_sensor_rig_matched": False,
        "control_applied": False,
    }

def run_worker(run_dir: Path, checkpoint: Path, device: str, *, follow:bool, poll_s: float) -> None:
    if not run_dir.is_dir():
        raise FileNotFoundError(run_dir)
    if poll_s <= 0 or not math.isfinite(poll_s):
        raise ValueError("poll_s must be finite and positive")

    policy, image_size, times_s = load_policy(checkpoint, device)
    tail = ManifestTail(run_dir / "samples.jsonl")
    done_marker = run_dir / "producer_done"
    processed = skipped = failures = 0
    pending = None
    
    print(f"[TF LIVE] following {tail.manifest}; follow={follow}", flush=True)
    try:
        while True:
            if pending is None:
                pending, missed = tail.poll_newest()
                skipped += missed
            if pending is None:
                if not follow:
                    raise ValueError("No complete recording found")
                if done_marker.exists():
                    break
                time.sleep(poll_s)
                continue
            record = pending
            pending = None
            targets = record.get("route", {}).get(
                "target_points_ego_forward_left_m", {}
            )
        
            if not isinstance(targets, dict) or any(
                targets.get(str(int(distance))) is None
                for distance in TARGET_DISTANCES_M
            ):
                skipped += 1
                print(
                    f"[TF LIVE SKIP] frame={record.get('frame_id')} "
                    "reason=insufficient_route_horizon",
                    flush=True,
                )
                continue
            try:
                payload = predict_record(
                    policy=policy,
                    record=record,
                    run_dir=run_dir,
                    image_size=image_size,
                    times_s=times_s,
                    device=device
                )
                write_prediction(run_dir, payload)
                processed += 1
                print(
                    f"[TF LIVE] frame={payload['frame_id']} "
                    f"inference={payload['inference_wall_s']:.3f}s "
                    f"processed={processed} skipped={skipped}",
                    flush=True,
                )
            except Exception as exc:
                failures += 1
                print(f"[TF LIVE ERROR] frame={record.get('frame_id')} {exc!r}", flush=True)
                if failures >= 3:
                    raise RuntimeError("Three TransFuser inference failures") from exc
            if not follow:
                break
            pending, missed = tail.poll_newest()
            skipped += missed
            if pending is None and done_marker.exists():
                break
    finally:
        print(f"[TF LIVE SUMMARY] processed={processed} skipped={skipped} errors={failures}", flush=True)

def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", type=Path, required=True)
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--device", choices=("cuda", "cpu"), default="cuda")
    parser.add_argument("--follow", action="store_true", help="Follow newly recorded samples until producer_done")
    parser.add_argument("--poll-s", type=float, default=0.05)
    args = parser.parse_args()
    run_worker(args.run_dir, args.checkpoint, args.device, follow=args.follow, poll_s=args.poll_s)


if __name__ == "__main__":
    main()
