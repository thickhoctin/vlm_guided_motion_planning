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

def build_training_config(
        *,
    output_dir=TRAINING_OUTPUT_DIR,
    num_train_epochs=3,
    max_steps=-1,
    eval_strategy="steps",
    save_strategy="steps",
    eval_steps=200,
    save_steps=200,
    load_best_model_at_end=True,
    learning_rate=1e-4,
    save_total_limit=2,
):
    return SFTConfig(
        output_dir=output_dir,

        # Full training run
        num_train_epochs=num_train_epochs,
        max_steps=max_steps,

        # GPU workload
        per_device_train_batch_size=1,
        per_device_eval_batch_size=1,
        gradient_accumulation_steps=2,
        dataloader_num_workers=0,

        # Optimization
        learning_rate=learning_rate,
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
        eval_strategy=eval_strategy,
        eval_steps=eval_steps,

        # Checkpoints
        save_strategy=save_strategy,
        save_steps=save_steps,
        save_total_limit=save_total_limit,
        load_best_model_at_end=load_best_model_at_end,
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

def build_lora_model(model):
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
    return model

def run_lora_training(
    train_examples,
    val_examples,
    *,
    training_args,
    adapter_dir,
    resume_from_checkpoint=None,
    initial_adapter_dir=None
):
    adapter_dir = Path(adapter_dir)
    if (adapter_dir / "adapter_config.json").is_file():
        raise FileExistsError(
            f"Output adapter already exists: {adapter_dir}"
        )
    if not torch.cuda.is_available():
        raise RuntimeError("CUDA is unavailable")

    if not train_examples or not val_examples:
        raise ValueError("Training and validation datasets must be non-empty")
    if initial_adapter_dir is not None:
        initial_adapter_dir = Path(initial_adapter_dir)

        if not (initial_adapter_dir / "adapter_config.json").is_file():
            raise FileNotFoundError(
                 f"Source LoRA adapter not found: {initial_adapter_dir}"
            )
        if initial_adapter_dir.resolve() == adapter_dir.resolve():
            raise ValueError("Source and destination adapter directories must differ")
        model_source = str(initial_adapter_dir)
    else:
        model_source = MODEL_NAME

    # 1. Load pretrained Qwen and its processor.
    model, processor = FastVisionModel.from_pretrained(
        model_name=model_source,
        load_in_4bit=False,
        dtype=torch.bfloat16,
        use_gradient_checkpointing="unsloth",
    )
    if initial_adapter_dir is None:
        # Attach LoRA adapters.
        model = build_lora_model(model)
    else:
        if not getattr(model,"peft_config", None):
            raise RuntimeError( "The source LoRA adapter was not loaded")
        print("Continuing LoRA from:", initial_adapter_dir)
    FastVisionModel.for_training(model)
    # Verify that exiting LoRA weights are trainable
    trainable_names = [
        name for name, p in model.named_parameters()
        if p.requires_grad
    ]   
    if not trainable_names:
        raise RuntimeError(
            "No trainable parameters! Check adapter loading."
        )
    if initial_adapter_dir is not None:
        unexpected = [
            name for name in trainable_names
            if "lora_" not in name.lower()
        ]

        if unexpected:
            raise RuntimeError(
                "Unexpected non-LoRA trainable parameters: "
                + str(unexpected[:5])
            )

        print("Trainable LoRA tensors:", len(trainable_names))
    count_parameters(model)
    

    # 3. Build multimodal data collator.
    collator = build_vision_collator(model, processor)

    # 4. Reuse the existing SFTTrainer pipeline.
    trainer = SFTTrainer(
        model=model,
        tokenizer=processor,
        data_collator=collator,
        train_dataset=train_examples,
        eval_dataset=val_examples,
        args=training_args,
    )

    # 5. Train or resume from a saved checkpoint.
    result = trainer.train(
        resume_from_checkpoint=resume_from_checkpoint
    )

    print("Training metrics:", result.metrics)
    print("Optimizer steps:", trainer.state.global_step)
    print("Best checkpoint:", trainer.state.best_model_checkpoint)
    print("Best validation loss:", trainer.state.best_metric)

    loss = result.metrics.get("train_loss")

    if trainer.state.global_step == 0:
        raise RuntimeError("No optimizer steps were completed")

    if loss is None or not math.isfinite(loss):
        raise RuntimeError(f"Invalid training loss: {loss}")

    # 6. Save the trained LoRA adapter and processor.
    adapter_dir.mkdir(parents=True, exist_ok=True)
    trainer.model.save_pretrained(adapter_dir)
    processor.save_pretrained(adapter_dir)

    print("Saved Automingo/DrivingVQA adapter to:", adapter_dir)

    return result.metrics

def main():
    if not torch.cuda.is_available():
        raise RuntimeError("CUDA is unavailable")
    gpu = torch.cuda.get_device_properties(0)
    print(f'GPU: {gpu.name}')
    print(f'VRAM GiB: {gpu.total_memory / 1024**3}')

    # Load training data
    train_examples, val_examples = prepare_datasets()
    run_lora_training(
        train_examples,
        val_examples,
        training_args=build_training_config(),
        adapter_dir=ADAPTER_DIR,
    )
    

if __name__ == "__main__":
    main()
