import unsloth
import torch
import argparse
from pathlib import Path
from unsloth import FastVisionModel
from scripts.train_qwen35_learning import (
    prepare_datasets,
    MODEL_NAME,
    ADAPTER_DIR,
)
from scripts.eval_metrics import parse_answer_keys
from scripts.prepare_driving_vqa import (
    load_annotations,
    load_image,
    convert_record_to_conversation,
    split_records_by_image,
)
@torch.inference_mode()
def generated_answer(model, processor, user_message, max_new_tokens=128):
    
    inputs = processor.apply_chat_template(
        [user_message],
        tokenize=True,
        add_generation_prompt=True,
        return_dict=True,
        return_tensors="pt",
    ) 
    inputs = inputs.to("cuda")
    output_ids = model.generate(
        **inputs,
        max_new_tokens=max_new_tokens,
        do_sample=False,
        eos_token_id=processor.tokenizer.convert_tokens_to_ids(
            "<|im_end|>"
        )
    )
    input_length = inputs["input_ids"].shape[-1]
    new_tokens = output_ids[0, input_length:]
    eos_id = processor.tokenizer.convert_tokens_to_ids(
        "<|im_end|>"
    )
    finished = new_tokens.numel() > 0 and new_tokens[-1].item() == eos_id
    answer = processor.tokenizer.decode(
        new_tokens,
        skip_special_tokens=False,
    )
    return answer, finished



def main():
    # adapter_path = Path(ADAPTER_DIR)
    # adapter_path = Path("outputs/qwen35_driving_lora_v1")
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--adapter",
        type=Path,
        default=Path("outputs/qwen35_driving_lora_v2"),
    )
    args = parser.parse_args()

    adapter_path = args.adapter

    if not (adapter_path / "adapter_config.json").is_file():
        raise FileNotFoundError(
            f"No saved LoRA adapter found at {adapter_path}"
        )
    # Load model
    model, processor = FastVisionModel.from_pretrained(
        model_name=str(adapter_path),
        load_in_4bit=False,
        dtype=torch.bfloat16,
    )
    print(f'Model loaded successfully: {MODEL_NAME}')
    FastVisionModel.for_inference(model)
    model.eval()
    print(f"Loaded trained adapter from: {adapter_path}")
    if not getattr(model, "peft_config", None):
        raise RuntimeError("LoRA adapter was not loaded!")

    print("Loaded adapters:", list(model.peft_config.keys()))

    print(
        "Adapter disabling supported:",
        hasattr(model, "disable_adapter")
    )

    train_examples, val_examples = prepare_datasets()
    baseline_correct = 0
    lora_correct = 0
    num_eval_examples = None
    lora_tp = 0
    lora_fp = 0
    lora_fn = 0
    eval_examples = (
        val_examples
        if num_eval_examples is None
        else val_examples[:num_eval_examples]
    )
    for i, example in enumerate(eval_examples):
        user_message = example["messages"][0]

        expected_response = example["messages"][1]["content"][0]["text"]
        expected = parse_answer_keys(expected_response)
        with model.disable_adapter():
            baseline_output, baseline_finished = generated_answer(model, processor, user_message)

        lora_output, lora_finished = generated_answer(model, processor,user_message)
        print("\nRAW BASELINE OUTPUT:")
        print(repr(baseline_output))

        print("\nRAW LORA OUTPUT:")
        print(repr(lora_output))
        baseline = parse_answer_keys(baseline_output)
        lora = parse_answer_keys(lora_output)

        baseline_correct += int(baseline==expected and baseline_finished)
        lora_correct += int(lora==expected and lora_finished)
        lora_tp += len(lora & expected)
        lora_fp += len(lora - expected)
        lora_fn += len(expected - lora)
        print(f"\nExample {i + 1}")
        print("Expected:", expected)
        print("Baseline:", baseline, "Finished:", baseline_finished,)
        print("LoRA:", lora, "Finished:", lora_finished,)

    total = len(eval_examples)

    baseline_accuracy = baseline_correct / total
    lora_accuracy = lora_correct / total
    precision = lora_tp / max(1, lora_tp + lora_fp)
    recall = lora_tp / max(1, lora_tp + lora_fn)

    f1 = (
        2 * precision * recall / (precision + recall)
        if precision + recall > 0
        else 0.0
    )

    print(f"LoRA precision: {precision:.1%}")
    print(f"LoRA recall: {recall:.1%}")
    print(f"LoRA F1: {f1:.1%}")

    print(f"Baseline accuracy: {baseline_accuracy:.1%}")
    print(f"LoRA accuracy: {lora_accuracy:.1%}")


if __name__ == "__main__":
    main()
