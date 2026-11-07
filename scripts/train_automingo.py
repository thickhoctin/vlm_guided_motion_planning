import torch
from unsloth import FastVisionModel
import argparse
from pathlib import Path

from scripts.prepare_automingo import (
    prepare_automingo_datasets,
)

from scripts.train_qwen35_learning import (
    MODEL_NAME,
    build_vision_collator,
    inspect_collator,
    build_lora_model,
    build_training_config,
    run_lora_training
)

FRAME_MODES = {
    1: ("image_3",),
    3: ("image_1", "image_3", "image_5"),
    5: ("image_1", "image_2", "image_3", "image_4", "image_5"),
}


def build_one_automingo_batch():

    train_examples, _ = prepare_automingo_datasets(
        frame_keys=("image_3",),
        max_train_examples=1,
        max_val_examples=1,
    )

    example = train_examples[0]
    if not torch.cuda.is_available():
        raise RuntimeError("CUDA is unavailable")
    # TODO 1:
    # Load the original Qwen model and processor.

    model, processor = FastVisionModel.from_pretrained(
        model_name=MODEL_NAME,
        load_in_4bit=False,
        dtype=torch.bfloat16,
        use_gradient_checkpointing='unsloth'
    )
    print(f'Model loaded successfully: {MODEL_NAME}')
    model = build_lora_model(model)
    FastVisionModel.for_training(model)

    # Create the collator using build_vision_collator().
    collator = build_vision_collator(model, processor)

    batch, supervised_text, example = inspect_collator(
        collator,
        processor,
        train_examples[0],
    )
    return batch, supervised_text, example

def main():
    parser = argparse.ArgumentParser(
        description="Fine-tune Qwen3.5-2B on Automingo"
    )
    parser.add_argument(
        "--frames", type=int, choices=(1,3,5), default=1
    )
    parser.add_argument(
        "--epochs", type=int, default=1
    )
    parser.add_argument(
        "--train-limit", type=int, default=None
    )
    parser.add_argument(
        "--val-limit", type=int, default=None
    )
    parser.add_argument(
        "--smoke", action="store_true"
    )
    parser.add_argument(
        "--resume", action="store_true"
    )
    parser.add_argument(
        "--experiment-name", type=str, default=None
    )
    parser.add_argument(
        "--initial-adapter", type=Path, default=None
    )
    parser.add_argument(
        "--learning-rate", type=float, default=1e-4
    )
    parser.add_argument(
        "--save-each-epoch", action="store_true"
    )

    args = parser.parse_args()
    if not 0 < args.learning_rate < 1:
        parser.error("--learning-rate must be between 0 and 1")

    if args.epochs < 1:
        parser.error("--epochs must be positive")

    if args.smoke and args.resume:
        parser.error("--smoke and --resume cannot be combined")

    # Keep experiment outputs separate from DrivingVQA.
    experiment_name = (
        args.experiment_name
        or f"qwen35_automingo_{args.frames}frames_v1"
    )

    # if args.smoke:
    #     experiment_name += "_smoke"

    adapter_dir = Path(
        f"outputs/{experiment_name}_lora"
    )
    training_output_dir = (
        f"outputs/{experiment_name}_training"
    )
    if args.initial_adapter is not None:
        if not (args.initial_adapter / "adapter_config.json").is_file():
            raise FileNotFoundError(
                f"Source adapter missing: {args.initial_adapter}"
            )

        if args.initial_adapter.resolve() == adapter_dir.resolve():
            raise ValueError("Source and output adapters must differ")

    if not args.resume:
        for path in (Path(training_output_dir), adapter_dir):
            if path.exists() and any(path.iterdir()):
                raise FileExistsError(
                    f"Output directory already contains files: {path}"
                )
    else:
        if not list(Path(training_output_dir).glob("checkpoint-*")):
            raise FileNotFoundError("No training checkpoint to resume")

    frame_keys = FRAME_MODES[args.frames]

    # Small run for real GPU/optimizer verification.
    train_limit = 16 if args.smoke else args.train_limit
    val_limit = 4 if args.smoke else args.val_limit

    print("Frames:", frame_keys)
    print("Experiment:", experiment_name)

    # Prepare the dataset.
    train_examples, val_examples = prepare_automingo_datasets(
        frame_keys=frame_keys,
        max_train_examples=train_limit,
        max_val_examples=val_limit,
    )
    # Schedule
    schedule = (
        "no" if args.smoke
        else "epoch" if args.save_each_epoch
        else "steps"
    )
    # The smoke test uses two optimizer steps,
    # without evaluation/checkpoint scheduling.
    training_args = build_training_config(
        output_dir=training_output_dir,
        num_train_epochs=args.epochs,
        max_steps=2 if args.smoke else -1,
        eval_strategy=schedule,
        save_strategy=schedule,
        eval_steps=400,
        save_steps=400,
        save_total_limit=3 if args.save_each_epoch else 2,
        load_best_model_at_end=not args.smoke,
    )

    # Reuse the entire DrivingVQA training engine.
    run_lora_training(
        train_examples,
        val_examples,
        training_args=training_args,
        adapter_dir=adapter_dir,
        initial_adapter_dir=args.initial_adapter,
        resume_from_checkpoint=True if args.resume else None,
    )


if __name__ == "__main__":
    main()