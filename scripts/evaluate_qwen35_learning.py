import unsloth
import torch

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
def generated_answer(model, processor, user_message):
    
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
        max_new_tokens=128,
        do_sample=False,
        eos_token_id=processor.tokenizer.convert_tokens_to_ids(
            "<|im_end|>"
        )
    )
    input_length = inputs["input_ids"].shape[-1]
    new_tokens = output_ids[0, input_length:]
    answer = processor.tokenizer.decode(
        new_tokens,
        skip_special_tokens=False,
    )
    return answer



def main():
    adapter_path = Path(ADAPTER_DIR)

    if not (adapter_path / "adapter_config.json").is_file():
        raise FileNotFoundError(
            f"No saved LoRA adapter found at {adapter_path}"
        )
    # Load model
    model, processor = FastVisionModel.from_pretrained(
        model_name=MODEL_NAME,
        load_in_4bit=False,
        dtype=torch.bfloat16,
        use_gradient_checkpointing='unsloth'
    )
    print(f'Model loaded successfully: {MODEL_NAME}')
    model = FastVisionModel.get_peft_model(
        model,
        finetune_vision_layers=False, # Don't train image encoder weight
        finetune_language_layers=True, 
        finetune_attention_modules=True,
        finetune_mlp_modules=False, # Skip mlp adapter
        r=8, # Small adapter rank
        lora_alpha=8, # LoRA scalling factor
        lora_dropout=0, # No dropout
        bias="none",
        random_state=3407,
    )
    train_examples, val_examples = prepare_datasets()
    baseline_correct = 0
    lora_correct = 0
    for i, example in enumerate(val_examples):
        user_message = example["messages"][0]

        expected_response = example["messages"][1]["content"][0]["text"]
        expected = parse_answer_keys(expected_response)
        with model.disable_adapter():
            baseline_ouput = generated_answer(model, processor, user_message)

        lora_output = generated_answer(model, processor,user_message)
        baseline = parse_answer_keys(baseline_ouput)
        lora = parse_answer_keys(lora_output)

        baseline_correct += int(baseline==expected)
        lora_correct += int(lora==expected)
        print(f"\nExample {i + 1}")
        print("Expected:", expected)
        print("Baseline:", baseline)
        print("LoRA:", lora)

    total = len(val_examples)

    baseline_accuracy = baseline_correct / total
    lora_accuracy = lora_correct / total

    print(f"Baseline accuracy: {baseline_accuracy:.1%}")
    print(f"LoRA accuracy: {lora_accuracy:.1%}")


if __name__ == "__main__":
    main()
