import json
import sys
import time
from pathlib import Path

import torch   
from PIL import Image
from transformers import AutoProcessor, AutoModelForMultimodalLM


MODEL_ID = "Qwen/Qwen3-VL-2B-Instruct"

PROMPT = """
Analyze the attached front-facing driving camera image.

Your task is to detect whether another road vehicle
occupies the ego vehicle's lane directly ahead.

This is a controlled CARLA obstacle-detection experiment,
not a complete traffic-rule decision system.

Rules:
1. If a car, truck, or bus is visible directly ahead
   in the ego lane, choose STOP.
2. If no vehicle occupies the ego lane ahead,
   choose KEEP_LANE.
3. If uncertain, choose STOP.

Do not assume a visible vehicle is moving or parked.
Do not invent distances, speeds, or traffic-light states.

Return ONLY a JSON object:
{
  "maneuver": "STOP",
  "reason": "A vehicle is directly ahead in the ego lane."
}
"""


def validate_response(raw: str) -> dict:
    # TODO 1: Parse raw using json.loads().
    fallback = {
        "maneuver": "STOP",
        "valid": False,
        "reason": "Invalid model output"
    }
    try:
        data = json.loads(raw)
    except json.JSONDecodeError as exc:
        return fallback
    # TODO 2: Verify that it is a dictionary.
    if not isinstance(data, dict):
        return fallback
    # TODO 3: Check that "maneuver" is either
    #         KEEP_LANE or STOP.
    maneuver = data.get("maneuver")
    if maneuver not in ("KEEP_LANE", "STOP"):
        return fallback
    # TODO 4: Require a nonempty string "reason".
    #
    # On success, return:
    # {"maneuver": ..., "valid": True, "reason": ...}
    #
    # On any invalid response, return:
    # {"maneuver": "STOP", "valid": False,
    #  "reason": "Invalid model output"}
    reason = data.get("reason")
    if not isinstance(reason, str) or not reason.strip():
        # raise ValueError("'reason' must me a nonemptyy string")
        return fallback
    return {"maneuver": maneuver, "valid": True, "reason": reason}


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

    processor = AutoProcessor.from_pretrained(MODEL_ID)
    model = AutoModelForMultimodalLM.from_pretrained(
        MODEL_ID,
        dtype=torch.float16,
        device_map="auto",
    )
    model.eval()

    messages = [{
        "role": "user",
        "content": [
            {"type": "image", "path": str(image_path)},
            {"type": "text", "text": PROMPT},
        ],
    }]

    inputs = processor.apply_chat_template(
        messages,
        tokenize=True,
        add_generation_prompt=True,
        return_dict=True,
        return_tensors="pt",
    ).to(model.device)
    print("Processor keys:", list(inputs.keys()))

    if "pixel_values" not in inputs:
        raise RuntimeError("VLM did not receive image pixels!")

    print("Image tensor:", inputs["pixel_values"].shape)
    torch.cuda.synchronize()
    start = time.perf_counter()

    with torch.inference_mode():
        output_ids = model.generate(
            **inputs,
            max_new_tokens=100,
            do_sample=False,
        )

    torch.cuda.synchronize()
    elapsed = time.perf_counter() - start

    input_length = inputs["input_ids"].shape[-1]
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
        "generation_seconds": round(elapsed, 3),
    }

    output_dir = Path("outputs/vlm")
    output_dir.mkdir(parents=True, exist_ok=True)

    output_path = output_dir / (
        image_path.stem + "_decision.json"
    )
    output_path.write_text(
        json.dumps(result, indent=2),
        encoding="utf-8",
    )

    print("Decision:", decision)
    print("Saved:", output_path)


if __name__ == "__main__":
    main()