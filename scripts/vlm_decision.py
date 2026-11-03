import json
import sys
import time
from pathlib import Path
import re
import torch   
from PIL import Image
from transformers import AutoProcessor, AutoModelForMultimodalLM


MODEL_ID = "Qwen/Qwen3-VL-2B-Instruct"

PROMPT = """
Analyze this forward-facing CARLA camera image.

PERCEPTION TASK ONLY:
Is there another vehicle (car, truck, or bus)
directly ahead, occupying the camera vehicle's lane?

Ignore traffic lights, road rules, and whether the
vehicle should brake. Only identify vehicle presence.

Return exactly one JSON object with:
- "vehicle_ahead": true, false, or null if uncertain
- "reason": a brief visual observation

Do not guess vehicle speed or distance.
Do not output Markdown or additional text.
"""




def validate_response(raw: str) -> dict:
    fallback = {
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

    ahead = data.get("vehicle_ahead")
    reason = data.get("reason")

    if type(ahead) is not bool:
        return fallback

    if not isinstance(reason, str) or not reason.strip():
        return fallback

    return {
        "vehicle_ahead": ahead,
        "maneuver": "STOP" if ahead else "KEEP_LANE",
        "valid": True,
        "reason": reason.strip()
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

    processor = AutoProcessor.from_pretrained(MODEL_ID)
    model = AutoModelForMultimodalLM.from_pretrained(
        MODEL_ID,
        dtype=torch.float16,
        device_map="auto",
    )
    model.eval()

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
            max_new_tokens=48,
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