from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path

TARGET_DISTANCES_M = (40.0, 60.0, 80.0)
EXPECTED_HISTORY_SECONDS = 1.0

def read_record(run_dir:Path, sample_index: int = 0) -> dict:
    samples = run_dir / "samples.jsonl"
    if sample_index < 0:
        raise ValueError("sample index must be non-negative")
    with samples.open(encoding="utf-8") as stream:
        for i, line in enumerate(stream):
            if i == sample_index:
                return json.loads(line)
    raise IndexError(f"Sample {sample_index} not present in {samples}")

def validate_record(run_dir:Path, record:dict) -> tuple[Path, Path, list[list[float]]]:
    """Validate the recording contract"""
    present = ("frame_id", "past_frame_id", "timestamp_s", "past_timestamp_s",
               "camera_now", "camera_past", "ego_speed_mps", "route")
    missing = [key for key in present if key not in record]
    if missing:
        raise ValueError(f"Recording missing keys:{missing}")
    frame_delta = int(record["frame_id"]) - int(record["past_frame_id"])
    time_delta = float(record["timestamp_s"]) - float(record["past_timestamp_s"])
    if frame_delta <= 0 or not math.isfinite(time_delta) or abs(time_delta - EXPECTED_HISTORY_SECONDS) > 0.08:
        raise ValueError(f"Expected frames 1 s apart; frame_delta={frame_delta}, dt={time_delta}")

    speed = float(record["ego_speed_mps"])
    if not math.isfinite(speed) or speed < 0.0:
        raise ValueError("Invalid ego speed")

    route = record["route"]["target_points_ego_forward_left_m"]
    points: list[list[float]] = []
    for distance in TARGET_DISTANCES_M:
        key = str(int(distance))
        point = route.get(key)
        if not isinstance(point, list) or len(point) != 2:
            raise ValueError(f"Missing or invalid {key} m route target")
        xy = [float(v) for v in point]
        if not all(math.isfinite(v) for v in xy):
            raise ValueError(f"Nonfinite {key} m target")
        points.append(xy)

    now_path = run_dir / record["camera_now"]
    past_path = run_dir / record["camera_past"]
    if not now_path.is_file() or not past_path.is_file():
        raise FileNotFoundError(f"Missing camera image(s): {past_path}, {now_path}")
    return past_path, now_path, points

def make_tensor(run_dir:Path, record:dict, width:int, height:int):
    if width <= 0 or height <= 0 or height % 2:
        raise ValueError("Invalid model image size for a two-row image")
    past_path, now_path, points = validate_record(run_dir, record)

    import cv2
    import numpy as np
    import torch
    from PIL import Image
    from py123d_garage.api.abstract_policy_tensors import NavigationConditioning
    from py123d_garage.policy.transfuser.features import TransfuserFeatures

    past_rgb = np.asanyarray(Image.open(past_path).convert("RGB"))
    now_rgb = np.asanyarray(Image.open(now_path).convert("RGB"))
    if past_rgb.shape != now_rgb.shape:
        raise ValueError("Past and current camera dimensions differ")
    row_height = height // 2
    past_row = cv2.resize(past_rgb, (width, row_height), interpolation=cv2.INTER_LINEAR)
    now_row = cv2.resize(now_rgb, (width, row_height), interpolation=cv2.INTER_LINEAR)
    stitched = np.concatenate([past_row, now_row], axis=0)
    # Change rgb to brg
    camera_feature= torch.from_numpy(stitched).permute(2,0,1).contiguous().unsqueeze(0)

    features = TransfuserFeatures(
        camera_feature=camera_feature,
        velocity=torch.tensor([[float(record["ego_speed_mps"])]], dtype=torch.float32),
    )
    navigation = NavigationConditioning(
        target_points=torch.tensor([points], dtype=torch.float32),
        # Heading
        target_point_headings=torch.zeros((1, len(points)), dtype=torch.float32),
    )
    return features, navigation

def verify_model_contract(policy) -> tuple[int, int]:
    cfg = policy.policy_config
    camera = cfg.camera_config
    conditioning = cfg.planning_conditioning_config
    if not cfg.backbone_config.latent:
        raise ValueError("This adapter requires camera-only latent TransFuser")
    if camera.past_camera_offset_us != 1_000_000 or camera.num_past_camera_rows != 1:
        raise ValueError("Expected exactly one camera frame at t-1s")
    if any(len(cameras) != 1 for cameras in camera.input_cameras.values()):
        raise ValueError("This adapter currently supports one front camera")
    if [float(x) for x in cfg.required_target_point_distances_m] != list(TARGET_DISTANCES_M):
        raise ValueError("Checkpoint target distances differ from recorder's 40/60/80m")
    if not conditioning.use_velocity:
        raise ValueError("Unexpected checkpoint: no scalar speed conditioning")
    if conditioning.use_velocity_vector or conditioning.use_acceleration_vector or conditioning.ego_history_duration_us:
        raise ValueError("Checkpoint requires ego state inputs not present in recording")
    return camera.image_width, camera.image_height

def run_inference(run_dir:Path, checkpoint: Path, sample_index: int, device:str, output:Path):
    import torch
    from py123d_garage.common.config_help import load_evaluation_config
    from py123d_garage.config.schema.evaluation.open_loop_config import OpenLoopBenchmarkConfig
    from py123d_garage.evaluation.help.policy_building import build_evaluation_policy


    if not checkpoint.is_file():
        raise FileNotFoundError(checkpoint)
    if not (checkpoint.parent / "config.yaml").is_file():
        raise FileNotFoundError(f"Missing config.yaml beside {checkpoint}")
    if device == "cuda" and not torch.cuda.is_available():
        raise RuntimeError("CUDA requested but not available in this environment")

    record = read_record(run_dir=run_dir, sample_index=sample_index)

    validate_record(run_dir, record)

    benchmark_config = load_evaluation_config(
        OpenLoopBenchmarkConfig, 
        "evaluate_open_loop",
        args=[f"policy_config.evaluation_checkpoint_files=[{checkpoint.resolve()}]"]
    )

    policy = build_evaluation_policy(benchmark_config.policy_config)
    # Experiment: reduce flow-matching iterations
    # policy.policy_config.planning_config.flow_config.num_inference_steps = 4
    # print(
    #     "[TF CONFIG] Flow steps:",
    #     policy.planning_decoder._config.planning_config.flow_config.num_inference_steps
    # )

    width, height = verify_model_contract(policy)
    features, navigation = make_tensor(run_dir, record, width, height)

    policy.to(device).eval()
    print(f"Checkpoint: {checkpoint}")
    print(f"Device: {device}; camera tensor: {tuple(features.camera_feature.shape)} uint8")
    print(f"Route targets: {navigation.target_points.tolist()}")
    print("WARNING: sensor rig is NOT matched to checkpoint; predictions are diagnostic only.")

    if device == "cuda":
        torch.cuda.synchronize()
    start = time.perf_counter()
    with torch.inference_mode():
        with torch.autocast(device_type="cuda", dtype=torch.float16, enabled=device == "cuda"):
            result = policy(features.to(device), navigation.to(device))
    if device == "cuda":
        torch.cuda.synchronize()
    elapsed = time.perf_counter() - start
    poses = result.ego_trajectory_se2[0].detach().float().cpu()
    if poses.ndim != 2 or poses.shape[1] != 3 or not bool(torch.isfinite(poses).all()):
        raise RuntimeError("Model returned invalid trajectory (expected Nx3 finite poses)")
    offsets = [float(t) / 1_000_000 for t in policy.policy_config.trajectory_offsets_us]
    if poses.shape[0] != len(offsets):
        raise RuntimeError("Trajectory length differs from model's time grid")
    payload = {
        "model": "TransFuser-K1 waypoint-only",
        "checkpoint": str(checkpoint),
        "frame_id": record["frame_id"],
        "time_s": offsets,
        "poses_ego_forward_left_yaw_rad": poses.tolist(),
        "inference_wall_s": elapsed,
        "model_sensor_rig_matched": False,
        "control_applied": False,
    }
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    print(f"Predicted {len(offsets)} poses; latency={elapsed:.3f}s")
    print("First three poses:", poses[:3].tolist())
    print("Saved:", output)

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", type=Path, required=True)
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--sample-index", type=int, default=0)
    parser.add_argument("--device", choices=("cpu", "cuda"), default="cuda")
    parser.add_argument("--output", type=Path, default=Path("outputs/transfuser_offline/first_prediction.json"))
    args = parser.parse_args()
    run_inference(args.run_dir, args.checkpoint, args.sample_index, args.device, args.output)


if __name__ == "__main__":
    main()