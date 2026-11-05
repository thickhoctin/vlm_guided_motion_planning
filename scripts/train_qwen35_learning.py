import unsloth
import torch
from pathlib import Path

from unsloth import FastVisionModel
from unsloth.trainer import UnslothVisionDataCollator
from trl import SFTTrainer, SFTConfig
from prepare_driving_vqa import load_annotations, load_image, convert_record_to_conversation, split_records_by_image


MODEL_NAME = "unsloth/Qwen3.5-2B"
DATA_DIR = Path("data/driving_vqa")
TRAIN_JSON = DATA_DIR / "train.json"

ADAPTER_DIR = Path("outputs/qwen35_driving_lora_smoke")

SEED = 3407
MAX_TRAIN_EXAMPLES = 16
MAX_VAL_EXAMPLES = 4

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
    train_records = train_records[:MAX_TRAIN_EXAMPLES]
    val_records = val_records[:MAX_VAL_EXAMPLES]
    train_examples = []
    val_examples = []
    for record in train_records:
        image_path = DATA_DIR / record["img_filename"]
        image = load_image(image_path)
        example = convert_record_to_conversation(image, record)
        train_examples.append(example)
    for record in val_examples:
            image_path = DATA_DIR / record["img_filename"]
            image = load_image(image_path)
            example = convert_record_to_conversation(image, record)
            val_examples.append(example)
    return train_examples, val_examples
    
def main():
    if not torch.cuda.is_available():
        raise RuntimeError("CUDA is unavailable")
    gpu = torch.cuda.get_device_properties(0)
    print(f'GPU: {gpu.name}')
    print(f'VRAM GiB: {gpu.total_memory / 1024**3}')
    train_examples, val_examples = prepare_datasets()

    print("Training examples:", len(train_examples))
    print("Validation examples:", len(val_examples))

    first = train_examples[0]

    print(first["messages"][0]["content"][1]["text"])
    print(first["messages"][1]["content"][0]["text"])

    # # Load model
    # model, processor = FastVisionModel.from_pretrained(
    #     model_name=MODEL_NAME,
    #     load_in_4bit=False,
    #     dtype=torch.bfloat16,
    #     use_gradient_checkpointing='unsloth'
    # )
    # print(f'Model loaded successfully: {MODEL_NAME}')
    # model = FastVisionModel.get_peft_model(
    #     model,
    #     finetune_vision_layers=False, # Don't train image encoder weight
    #     finetune_language_layers=True, 
    #     finetune_attention_modules=True,
    #     finetune_mlp_modules=False, # Skip mlp adapter
    #     r=8, # Small adapter rank
    #     lora_alpha=8, # LoRA scalling factor
    #     lora_dropout=0, # No dropout
    #     bias="none",
    #     random_state=3407,
    # )
    # count_parameters(model)

    # Load training data
    

if __name__ == "__main__":
    main()