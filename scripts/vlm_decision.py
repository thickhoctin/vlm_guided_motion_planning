import json
import unsloth
import sys
import time
from pathlib import Path
import re
import torch
from unsloth import FastVisionModel   
from PIL import Image
from transformers import AutoProcessor, AutoModelForMultimodalLM
import os
import statistics

MODEL_ID = os.environ.get(
    "VLM_MODEL_ID",
    "Qwen/Qwen3.5-2B"
)

# PROMPT = """
# You are analyzing one image from a forward-facing
# camera mounted on the ego vehicle in CARLA.

# The ego vehicle is BEHIND the camera and is NOT
# visible in this image.

# TASK:
# Determine whether a DIFFERENT vehicle (car, truck,
# or bus) is visibly occupying the ego vehicle's
# driving lane ahead.

# IMPORTANT RULES:
# - Set vehicle_ahead=true ONLY if a distinct vehicle
#   body is actually visible in the image.
# - A vehicle seen from behind ahead of the camera
#   is another vehicle.
# - Look for a recognizable car, truck, or bus body.
# - Road markings, yellow lane lines, shadows,
#   buildings, poles, and traffic signs are NOT vehicles.
# - Do NOT infer a vehicle merely because the image
#   shows a driving lane.
# - Ignore any visible parts of the ego vehicle.
# - If no other vehicle is visible ahead, return false.
# - If an object may be a vehicle but is unclear,
#   return null.
# - When true, describe the vehicle's appearance
#   and approximate location in the image.

# Return exactly one JSON object containing:

# - "vehicle_ahead":
#     true  = a clearly visible car, truck, or bus is
#             occupying the ego vehicle's lane ahead
#     false = no such vehicle is visible
#     null  = the image is too ambiguous to determine

# - "reason":
#     A short description of the visual evidence. Maximum 10 words.
#     If a vehicle is present, describe its actual
#     appearance and location.
#     If absent, explain what is visible instead.

# Do not copy example descriptions.
# Do not invent objects.
# Do not output Markdown or additional text.
# """

# PROMPT = """
# Analyze the following driving-scene frame.
# Answer the question using visual evidence.
# Do not invent objects, signs, or events.

# REQUIRED RESPONSE FORMAT:
# Answer: <short answer>
# Reasoning: <brief explanation>

# Question:
# Is another vehicle visible directly ahead in the
# ego vehicle's driving lane?
# """

PROMPT = """
Analyze this image from the front camera
of an autonomous vehicle.

TASK 1:
Determine whether another car, truck, 
or bus is visible ahead.

TASK 2:
Determine whether that vehicle occupies
the ego vehicle's current driving lane.

Rules:
- vehicle_visible: true if another vehicle is visible.
- vehicle_ahead: true if it occupies the ego lane.
- vehicle_ahead: false if the ego lane is clear.
- vehicle_ahead: null if lane occupancy is uncertain.
- Use visual evidence only.

Return exactly one compact JSON object with:
- "vehicle_visible": boolean
- "vehicle_ahead": boolean or null
- "reason": maximum 4 words

Output JSON on ONE line.
No explanations outside JSON.
No Markdown.
"""




def validate_response(raw: str) -> dict:
    fallback = {
        "vehicle_visible": None,
        "vehicle_ahead": None,
        "maneuver": "STOP",
        "valid": False,
        "reason": "Invalid or uncertain perception"
    }

    if not isinstance(raw, str):
        return fallback

    # Remove an optional Markdown JSON code fence.
    cleaned = raw.strip()

    match = re.fullmatch(
        r"```(?:json)?[ \t]*\r?\n(.*?)\r?\n```",
        cleaned,
        flags=re.DOTALL | re.IGNORECASE,
    )

    if match:
        cleaned = match.group(1).strip()

    try:
        data = json.loads(cleaned)
    except json.JSONDecodeError:
        return fallback

    if not isinstance(data, dict):
        return fallback
    vehicle_visible = data.get("vehicle_visible")
    ahead = data.get("vehicle_ahead")
    reason = data.get("reason")

    if type(vehicle_visible) is not bool or vehicle_visible is not None:
        return fallback

    if type(ahead) is not bool or ahead is not None:
        return fallback

    if not isinstance(reason, str) or not reason.strip():
        return fallback
    if vehicle_visible == False and ahead == True:
        return fallback

    return {
        "vehicle_visible": vehicle_visible,
        "vehicle_ahead": ahead,
        "maneuver": "STOP" if ahead else "KEEP_LANE",
        "valid": True,
        "reason": reason.strip()
    }

def load_qwen(model_id: str):
    if not torch.cuda.is_available():
        raise RuntimeError("CUDA unavailable")
    print("Loading model:", model_id)
    torch.cuda.synchronize()
    load_start = time.perf_counter()
    model, processor = FastVisionModel.from_pretrained(
        model_name=str(model_id),
        load_in_4bit=False,
        dtype=torch.bfloat16,
        device_map="auto"
    )
    FastVisionModel.for_inference(model)
    model.eval()

    torch.cuda.synchronize()
    load_seconds = time.perf_counter() - load_start
    print(f"[PROFILE] model_load_s={load_seconds:.3f}")
    print("[PROFILE] device_map=", getattr(model, "hf_device_map","not_exposed"))
    if not getattr(model, "peft_config", None):
            raise RuntimeError("LoRA adapter was not loaded")
    return model, processor

def infer_frame(model, processor, rgb_image):
    messages = [
        {
            "role": "user",
            "content": [
                {"type": "image", "image": rgb_image},
                {"type": "text", "text": PROMPT},
            ],
        }
    ]
    torch.cuda.synchronize()
    preprocess_start = time.perf_counter()
    inputs = processor.apply_chat_template(
        messages,
        tokenize=True,
        add_generation_prompt=True,
        return_dict=True,
        return_tensors="pt",
    ).to(model.device)
    torch.cuda.synchronize()
    preprocess_seconds = time.perf_counter() - preprocess_start
    print(f"[PROFILE] preprocess_s={preprocess_seconds}")
    print("Processor keys:", list(inputs.keys()))
    input_length = inputs["input_ids"].shape[-1]
    torch.cuda.synchronize()
    start_infer = time.perf_counter()
    with torch.inference_mode():
        output_ids = model.generate(
            **inputs,
            max_new_tokens=48,
            do_sample=False,
        )
    torch.cuda.synchronize()
    elapsed_run = time.perf_counter() - start_infer
    new_tokens = output_ids.shape[-1] - inputs["input_ids"].shape[-1]
    print(
        f"[PROFILE] "
        f"latency_s={elapsed_run:.3f} "
        f"tokens={new_tokens} "
        f"effective_tokens_per_s="
        f"{new_tokens / elapsed_run:.2f}",
        flush=True,
    )
    raw = processor.decode(
        output_ids[0][input_length:],
        skip_special_tokens=True,
    ).strip()

    print("Raw model output:", raw)

    decision = validate_response(raw)

    return {
        "raw_output": raw,
        "decision": decision,
        "tokens": new_tokens,
        "preprocess_seconds": preprocess_seconds,
        "generation_seconds": round(elapsed_run, 3),
    }

    
def main():
    image_path = Path(sys.argv[1]).resolve()

    if not image_path.is_file():
        raise FileNotFoundError(image_path)

    if not torch.cuda.is_available():
        raise RuntimeError("CUDA not available")

    with Image.open(image_path) as image:
        rgb_image = image.convert("RGB")
        print("Image resolution:", image.size)
    print("Input image:", image_path)
    print("Resolution:", rgb_image.size)
    messages = [
        {
            "role": "user",
            "content": [
                {"type": "image", "image": rgb_image},
                {"type": "text", "text": PROMPT},
            ],
        }
    ]
    print("Loading model:", MODEL_ID)
    # Measure a start up time
    torch.cuda.synchronize()
    load_start = time.perf_counter()
    # processor = AutoProcessor.from_pretrained(MODEL_ID)
    model, processor = FastVisionModel.from_pretrained(
        MODEL_ID,
        dtype=torch.bfloat16,
        device_map="auto",
    )
    FastVisionModel.for_inference(model)
    model.eval()
    torch.cuda.synchronize()
    load_seconds = time.perf_counter() - load_start
    print(f"[PROFILE] model_load_s={load_seconds:.3f}")
    print("[PROFILE] device_map=", getattr(model, "hf_device_map","not_exposed"))

    if not getattr(model, "peft_config", None):
        raise RuntimeError("LoRA adapter was not loaded")

    print("[VLM] Active LoRA:", list(model.peft_config.keys()))
    torch.cuda.synchronize()
    preprocess_start = time.perf_counter()
    inputs = processor.apply_chat_template(
        messages,
        tokenize=True,
        add_generation_prompt=True,
        return_dict=True,
        return_tensors="pt",
    ).to(model.device)
    torch.cuda.synchronize()
    preprocess_seconds = time.perf_counter() - preprocess_start
    print(f"[PROFILE] preprocess_s={preprocess_seconds}")
    print("Processor keys:", list(inputs.keys()))

    if "pixel_values" not in inputs:
        raise RuntimeError("VLM did not receive image pixels!")

    print("Image tensor:", inputs["pixel_values"].shape)
    # torch.cuda.synchronize()
    # start = time.perf_counter()

    # with torch.inference_mode():
    #     output_ids = model.generate(
    #         **inputs,
    #         max_new_tokens=48,
    #         do_sample=False,
    #     )

    # torch.cuda.synchronize()
    # elapsed = time.perf_counter() - start
    profile_enabled = os.environ.get("VLM_PROFILE","0") == "1"
    warmups = 2 if profile_enabled else 0
    measured_runs = 6 if profile_enabled else 1
    latencies = []
    results = []
    input_length = inputs["input_ids"].shape[-1]
    torch.cuda.reset_peak_memory_stats()
    for i in range(warmups + measured_runs):
        torch.cuda.synchronize()
        start = time.perf_counter()
        with torch.inference_mode():
            output_ids = model.generate(
                **inputs,
                max_new_tokens=48,
                do_sample=False,
            )
        torch.cuda.synchronize()
        elapsed_run = time.perf_counter() - start
        new_tokens = output_ids.shape[-1] - inputs["input_ids"].shape[-1]
        phase = "warmup" if i < warmups else "measured"

        print(
            f"[PROFILE] run={i + 1} "
            f"phase={phase} "
            f"latency_s={elapsed_run:.3f} "
            f"tokens={new_tokens} "
            f"effective_tokens_per_s="
            f"{new_tokens / elapsed_run:.2f}",
            flush=True,
        )
        raw = processor.decode(
            output_ids[0][input_length:],
            skip_special_tokens=True,
        ).strip()
    
        print("Raw model output:", raw)
    
        decision = validate_response(raw)
    
        result = {
            "model": MODEL_ID,
            "image": str(image_path),
            "raw_output": raw,
            "decision": decision,
            "generation_seconds": round(elapsed_run, 3),
        }
        results.append(result)

        if i >= warmups:
            latencies.append(elapsed_run)
    # Preserve the existing per-inference result.
    elapsed_run = latencies[-1]

    if profile_enabled:
        print(
            f"[PROFILE] warm_median_s="
            f"{statistics.median(latencies):.3f}"
        )
        print(
            f"[PROFILE] warm_min_s={min(latencies):.3f} "
            f"warm_max_s={max(latencies):.3f}"
        )
        print(
            f"[PROFILE] peak_pytorch_vram_gib="
            f"{torch.cuda.max_memory_allocated() / 1024**3:.3f}"
        )


    # input_tokens = inputs["input_ids"].shape[-1]
    # output_tokens = output_ids.shape[-1] - input_tokens

    # print(
    #     f"[VLM PERF] "
    #     f"input_tokens={input_tokens} "
    #     f"visual_patches={inputs['pixel_values'].shape[0]} "
    #     f"output_tokens={output_tokens} "
    #     f"latency={elapsed:.3f}s "
    #     f"tokens_per_second={output_tokens / elapsed:.2f}",
    #     flush=True,
    # )

    output_dir = Path("outputs/vlm")
    output_dir.mkdir(parents=True, exist_ok=True)

    output_path = output_dir / (
        image_path.stem + "_decision.json"
    )
    output_path.write_text(
        json.dumps(results, indent=2),
        encoding="utf-8",
    )

    print("Decision:", decision)
    print("Saved:", output_path)


if __name__ == "__main__":
    main()