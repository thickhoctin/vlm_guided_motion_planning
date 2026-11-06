import unsloth
import torch
from pathlib import Path
import math

from unsloth import FastVisionModel
from unsloth.trainer import UnslothVisionDataCollator
from trl import SFTTrainer, SFTConfig
from scripts.prepare_driving_vqa import load_annotations, load_image, convert_record_to_conversation, split_records_by_image


MODEL_NAME = "unsloth/Qwen3.5-2B"
DATA_DIR = Path("data/driving_vqa")
TRAIN_JSON = DATA_DIR / "train.json"

ADAPTER_DIR = Path("outputs/qwen35_driving_lora_v2")
TRAINING_OUTPUT_DIR = "outputs/qwen35_training_v2"
SEED = 3407
MAX_TRAIN_EXAMPLES = None
MAX_VAL_EXAMPLES = None

def count_parameters(model):
    total = sum(p.numel() for p in model.parameters())
    trainable = sum(p.numel() for p in model.parameters() if p.requires_grad)
    percentage = trainable / total * 100.0
    print(f"Total parameters: {total:,}")
    print(f"Trainable parameters: {trainable:,}")
    print(f"Trainable percentage: {percentage:.4f}%")

def prepare_datasets():
    raw_data = load_annotations(TRAIN_JSON)
    records = list(raw_data.values())
    print("Total records:", len(records))
    train_records, val_records = split_records_by_image(
        records,
        val_fraction=0.1,
        seed=SEED
    )
    if MAX_TRAIN_EXAMPLES is not None:
        train_records = train_records[:MAX_TRAIN_EXAMPLES]
    if MAX_VAL_EXAMPLES is not None:
        val_records = val_records[:MAX_VAL_EXAMPLES]
    
    train_examples = []
    val_examples = []
    for record in train_records:
        image_path = DATA_DIR / record["img_filename"]
        image = load_image(image_path)
        example = convert_record_to_conversation(image, record)
        train_examples.append(example)
    for record in val_records:
        image_path = DATA_DIR / record["img_filename"]
        image = load_image(image_path)
        example = convert_record_to_conversation(image, record)
        val_examples.append(example)
    assert len(train_examples) > 1000, "Training set unexpectedly small"
    assert len(val_examples) > 100, "Validation set unexpectedly small"

    print("Training examples:", len(train_examples))
    print("Validation examples:", len(val_examples))
    return train_examples, val_examples

def inspect_collator(collator, processor, example):

    batch = collator([example])
    print("\nBATCH KEYS:")
    print(list(batch.keys()))
    # inspect the tensors
    for name, value in batch.items():
        if isinstance(value, torch.Tensor):
            print(
                name,
                "shape:", tuple(value.shape),
                "dtype:", value.dtype,
            )
    # Inspect which tokens will be trained
    labels = batch["labels"]

    print("Labels shape:", labels.shape)
    # identify supervised token
    mask = labels[0] != -100

    print("Total positions:", labels[0].numel())
    print("Supervised positions:", int(mask.sum().item()))
    print("Ignored positions:", int((~mask).sum().item()))
    selected = labels[0][mask]

    print(selected)
    # Decode the supervised tokens
    supervised_ids = labels[0][mask].cpu().tolist()

    supervised_text = processor.tokenizer.decode(
        supervised_ids,
        skip_special_tokens=False,
    )

    print("\nSUPERVISED TEXT:")
    print(supervised_text)
    assert mask.any().item(), "No supervised tokens found!"

    # assert "Correct answers:" in supervised_text

    # assert "Explanation:" in supervised_text

    # assert "Analyze the driving scene" not in supervised_text
    return batch, supervised_text, example

def build_training_config():
    return SFTConfig(
        output_dir=TRAINING_OUTPUT_DIR,

        # Full training run
        num_train_epochs=3,
        max_steps=-1,

        # GPU workload
        per_device_train_batch_size=1,
        per_device_eval_batch_size=1,
        gradient_accumulation_steps=2,
        dataloader_num_workers=0,

        # Optimization
        learning_rate=1e-4,
        warmup_steps=0,
        lr_scheduler_type="cosine",
        warmup_ratio=0.03,
        optim="adamw_8bit",
        weight_decay=0.0001,
        max_grad_norm=1.0,

        # Numeric precision
        bf16=True,
        fp16=False,

        # Validation
        eval_strategy="steps",
        eval_steps=200,

        # Checkpoints
        save_strategy="steps",
        save_steps=200,
        save_total_limit=2,
        load_best_model_at_end=True,
        metric_for_best_model="eval_loss",
        greater_is_better=False,

        # Logging
        logging_steps=1,
        seed=SEED,
        report_to="none",

        # Multimodal training settings
        remove_unused_columns=False,
        dataset_text_field="",
        dataset_kwargs={"skip_prepare_dataset": True},
        max_length=2048
    )
def build_vision_collator(model, processor):
    collator = UnslothVisionDataCollator(
            model,
            processor,
            max_seq_length=2048,
            resize="max",
            train_on_responses_only=True,
            instruction_part="<|im_start|>user\n",
            response_part="<|im_start|>assistant\n",
        )
    return collator

def main():
    if not torch.cuda.is_available():
        raise RuntimeError("CUDA is unavailable")
    gpu = torch.cuda.get_device_properties(0)
    print(f'GPU: {gpu.name}')
    print(f'VRAM GiB: {gpu.total_memory / 1024**3}')

    # Load training data
    train_examples, val_examples = prepare_datasets()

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
    count_parameters(model)
    FastVisionModel.for_training(model)
    formatted = processor.apply_chat_template(
        train_examples[0]["messages"],
        tokenize=False,
        add_generation_prompt=False,
    )

    print("TEMPLATE START:")
    print(repr(formatted[:350]))

    print("TEMPLATE END:")
    print(repr(formatted[-500:]))
    USER_MARKER =  "<|im_start|>user\n"
    ASSISTANT_MARKER = "<|im_start|>assistant\n"
    assert USER_MARKER in formatted
    assert ASSISTANT_MARKER in formatted
    
    collator = build_vision_collator(model, processor)
    # inspect_collator(
    #     collator,
    #     processor,
    #     train_examples[0],
    # )
    training_args = build_training_config()
    trainer = SFTTrainer(
        model=model,
        tokenizer=processor,
        data_collator=collator,
        train_dataset=train_examples,
        eval_dataset=val_examples,
        args=training_args,
    )
    print("Starting LoRA training...")

    training_result = trainer.train()

    print("Training finished!")
    print("Training metrics:", training_result.metrics)
    metrics = training_result.metrics

    print("Optimizer steps:", trainer.state.global_step)

    loss = metrics.get("train_loss")
    print("Final mean training loss:", loss)

    assert trainer.state.global_step > 2, (
        "Full training did not finish the expected updates"
    )

    assert loss is not None and math.isfinite(loss), (
        "Training loss is missing, NaN or infinite"
    )

    print("Optimizer steps:", trainer.state.global_step)
    print("Best checkpoint:", trainer.state.best_model_checkpoint)
    print("Best validation loss:", trainer.state.best_metric)

    model.save_pretrained(ADAPTER_DIR)
    processor.save_pretrained(ADAPTER_DIR)

    print("Saved trained adapter to:", ADAPTER_DIR)

    
    

if __name__ == "__main__":
    main()
