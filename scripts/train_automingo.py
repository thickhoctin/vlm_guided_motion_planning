import torch
from unsloth import FastVisionModel

from scripts.prepare_automingo import (
    prepare_automingo_datasets,
)

from scripts.train_qwen35_learning import (
    MODEL_NAME,
    build_vision_collator,
    inspect_collator
)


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
    #
    # Reuse FastVisionModel.from_pretrained()
    # configuration from train_qwen35_learning.py.
    #
    # Use:
    # load_in_4bit=False
    # dtype=torch.bfloat16
    # use_gradient_checkpointing="unsloth"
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
    FastVisionModel.for_training(model)

    # TODO 2:
    # Create the collator using build_vision_collator().
    collator = build_vision_collator(model, processor)
    # TODO 3:
    # Pass [example] to the collator to create a batch.
    batch, supervised_text, example = inspect_collator(
        collator,
        processor,
        train_examples[0],
    )
    # TODO 4:
    # Extract batch["labels"].
    # Find all labels that are not -100.

    # TODO 5:
    # Decode those labels using:
    # processor.tokenizer.decode(...)
    # with skip_special_tokens=False.

    # Return:
    # batch, supervised_text, example
    return batch, supervised_text, example