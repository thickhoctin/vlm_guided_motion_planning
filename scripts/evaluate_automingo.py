import unsloth
import torch
import argparse
import json
import random
import re
from pathlib import Path
from unsloth import FastVisionModel

def normalize_answer(text:str) -> str:
    text = re.sub(r"\s+", " ", text.casefold()).strip()
    return text.strip(" .,!?:;\"'`")

def extract_answer(text:str):
    """
    Extract the answer without including its reasoning.
    Returns (answer, follows_required_format).
    """
    clean = re.sub(
        r"<think>.*?</think>",
        "",
        text,
        flags=re.IGNORECASE | re.DOTALL,
    )
    clean = re.sub(r"<\|[^>]+\|>", "", clean)
    match = re.search(
        r"(?im)^[ \t]*\**Answer\**[ \t]*:[ \t]*(.*)$",
        clean,
    )
    if match:
        return match.group(1).strip(), True
    # Baseline models might reply without "Answer:".
    lines = [line.strip() for line in clean.splitlines()
             if line.strip()]

    return (lines[0], False) if lines else ("", False)

def yes_no_label(answer:str):
    """
    Recognize yes/no answer. Only take yes, no follow with a comma
    """
    answer = normalize_answer(answer)
    match = re.match(r"^(yes|no)(?=$|[.,;:!?])", answer)
    return match.group(1) if match else None


def main():
    parser = argparse.ArgumentParser(
        description="Evaluate baseline vs Automingo LoRA"
    )
    parser.add_argument(
        "--frames", type=int, choices=(1, 3, 5), default=5
    )
    parser.add_argument(
        "--adapter", type=Path, default=None
    )
    parser.add_argument(
        "--limit", type=int, default=None
    )
    parser.add_argument(
        "--max-new-tokens", type=int, default=192
    )
    parser.add_argument(
        "--output", type=Path, default=None
    )
    args = parser.parse_args()

    if args.limit is not None and args.limit <= 0:
        parser.error("--limit must be positive")

    # Import GPU related modules
    from datasets import load_dataset
    from scripts.train_automingo import FRAME_MODES
    from scripts.prepare_automingo import (
        convert_automingo_to_conversation,
    )
    from scripts.evaluate_qwen35_learning import generated_answer

    frame_keys = FRAME_MODES[args.frames]

    adapter_path = args.adapter or Path(
        f"outputs/qwen35_automingo_{args.frames}frames_v1_lora"
    )

    if not (adapter_path / "adapter_config.json").is_file():
        raise FileNotFoundError(f"Adapter not found: {adapter_path}")
    if not torch.cuda.is_available():
        raise RuntimeError("CUDA GPU required")

    # Load validation split
    validation = load_dataset(
        "parquet",
        data_files={"validation": "data/automingo/data/validation-*.parquet"},

    )["validation"]

    validation = validation.select_columns([
        "scene_id",
        "question",
        "ground_truth_answer",
        "ground_truth_reasoning",
        *frame_keys
    ])

    # Make a subset for validation
    if args.limit is not None:
        indices = random.Random(3407).sample(
            range(len(validation)),
            min(args.limit, len(validation)),
        )
        validation = validation.select(sorted(indices))

    print("Validation examples:", len(validation))
    print("Frames:", frame_keys)

    model, processor = FastVisionModel.from_pretrained(
        model_name=str(adapter_path),
        load_in_4bit=False,
        dtype=torch.bfloat16,
    )
    FastVisionModel.for_inference(model)
    model.eval()
    if not getattr(model, "peft_config", None):
        raise RuntimeError("LoRA adapter was not loaded")

    if not hasattr(model, "disable_adapter"):
        raise RuntimeError("Adapter disabling unavailable")
    output_path = args.output or Path(
        f"outputs/automingo_eval_{args.frames}frames.jsonl"
    )
    output_path.parent.mkdir(parents=True, exist_ok=True)
    stats = {
        name: {
            "exact": 0,
            "complete_exact": 0,
            "finished": 0,
            "formatted": 0,
            "yes_no_correct": 0,
        }
        for name in ("baseline", "lora")
    }
    yes_no_total = 0

    with output_path.open("w", encoding="utf-8") as output_file:
        for i in range(len(validation)):
            record = validation[i]
            converation = convert_automingo_to_conversation(
                record,
                frame_keys=frame_keys,
            )
            user_message = converation["messages"][0]
            expected = record["ground_truth_answer"]
            expected_normalized = normalize_answer(expected)

            if expected_normalized in ("yes", "no"):
                yes_no_total += 1

            # Baseline model
            with model.disable_adapter():
                baseline_raw, baseline_finished = generated_answer(
                    model,
                    processor,
                    user_message,
                    max_new_tokens=args.max_new_tokens
                )
            # With Adapter model
            lora_raw, lora_finished = generated_answer(
                model,
                processor,
                user_message,
                max_new_tokens=args.max_new_tokens
            )
            result = {
                "scene_id": record["scene_id"],
                "question": record["question"],
                "expected": expected,
                "baseline": {},
                "lora": {},
            }

            for name, raw, finished in (
                ("baseline", baseline_raw, baseline_finished),
                ("lora", lora_raw, lora_finished),
            ):
                prediction, formatted = extract_answer(raw)

                exact = (
                    bool(prediction)
                    and normalize_answer(prediction) == expected_normalized
                )

                binary_correct = (
                    expected_normalized in ("yes", "no")
                    and yes_no_label(prediction) == expected_normalized
                )

                stats[name]["exact"] += int(exact)
                stats[name]["complete_exact"] += int(exact and finished)
                stats[name]["finished"] += int(finished)
                stats[name]["formatted"] += int(formatted)
                stats[name]["yes_no_correct"] += int(binary_correct)

                result[name] = {
                    "answer": prediction,
                    "raw": raw,
                    "finished": finished,
                    "formatted": formatted,
                    "exact": exact,
                    "yes_no_correct": binary_correct,
                }
            output_file.write(
                json.dumps(result, ensure_ascii=False) + "\n"
            )
            output_file.flush()
            # Print every 10 iteration
            if (i + 1) % 10 == 0 or i + 1 == len(validation):
                print(
                    f"Evaluated {i + 1}/{len(validation)} "
                    f"| Baseline exact: {stats['baseline']['exact']} "
                    f"| LoRA exact: {stats['lora']['exact']}"
                )
    total = len(validation)
    summary = {
        "num_examples": total,
        "num_yes_no": yes_no_total,
        "frames": args.frames,
        "adapter": str(adapter_path),
    }

    for name in ("baseline", "lora"):
        s = stats[name]
        summary[name] = {
            "exact_accuracy": s["exact"] / total,
            "complete_exact_accuracy": s["complete_exact"] / total,
            "completion_rate": s["finished"] / total,
            "format_rate": s["formatted"] / total,
            "yes_no_accuracy": (
                s["yes_no_correct"] / yes_no_total
                if yes_no_total else None
            ),
        }

    summary_path = output_path.with_suffix(".summary.json")
    summary_path.write_text(
        json.dumps(summary, indent=2, ensure_ascii=False),
        encoding="utf-8",
    )


if __name__ == "__main__":
    main()
