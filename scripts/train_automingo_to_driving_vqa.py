
import argparse
from pathlib import Path

from scripts.train_qwen35_learning import (
    prepare_datasets,
    build_training_config,
    run_lora_training,
)


SOURCE_ADAPTER = Path(
    "outputs/qwen35_automingo_5frames_v1_lora"
)

EXPERIMENT = "qwen35_automingo_to_driving_3ep_v1"


def main():
    parser = argparse.ArgumentParser(
        description="Continue Automingo LoRA on DrivingVQA"
    )
    parser.add_argument("--smoke", action="store_true")
    parser.add_argument("--resume", action="store_true")
    args = parser.parse_args()

    if args.smoke and args.resume:
        parser.error("--smoke and --resume cannot be combined")

    if not (SOURCE_ADAPTER / "adapter_config.json").is_file():
        raise FileNotFoundError(
            f"Missing source adapter: {SOURCE_ADAPTER}"
        )

    name = EXPERIMENT + ("_smoke" if args.smoke else "")

    training_dir = Path(f"outputs/{name}_training")
    adapter_dir = Path(f"outputs/{name}_lora")

    # Prevent accidental overwriting of earlier experiments.
    if not args.resume:
        for path in (training_dir, adapter_dir):
            if path.exists() and any(path.iterdir()):
                raise FileExistsError(
                    f"{path} already contains files. "
                    "Use a new experiment name or --resume."
                )
    else:
        if not list(training_dir.glob("checkpoint-*")):
            raise FileNotFoundError(
                "No Stage-2 checkpoints found to resume"
            )

    print("Source adapter:", SOURCE_ADAPTER)
    print("Training output:", training_dir)
    print("Final adapter:", adapter_dir)

    # Reuse the SAME DrivingVQA split as previous experiments.
    train_examples, val_examples = prepare_datasets()

    # New optimizer and schedule; 3 epochs on DrivingVQA.
    training_args = build_training_config(
        output_dir=str(training_dir),
        num_train_epochs=3,
        max_steps=2 if args.smoke else -1,
        learning_rate=2e-5,
        eval_strategy="no" if args.smoke else "epoch",
        save_strategy="no" if args.smoke else "epoch",
        save_total_limit=3,
        load_best_model_at_end=not args.smoke,
    )

    run_lora_training(
        train_examples,
        val_examples,
        training_args=training_args,
        adapter_dir=adapter_dir,
        initial_adapter_dir=SOURCE_ADAPTER,
        resume_from_checkpoint=True if args.resume else None,
    )


if __name__ == "__main__":
    main()
